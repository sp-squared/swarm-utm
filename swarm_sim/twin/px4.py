"""Tier B plant: PX4 SITL (SIH, no Gazebo) flown through MAVSDK.

One PX4 instance per vehicle slot (`px4 -i k`, MAVLink offboard port 14540 + k). Each vehicle runs the
same waypoint logic and guidance law as Tier A (`swarm_sim.sim.follow`, `_guidance`) and sends the
result to PX4 as offboard velocity setpoints, so the difference between a Tier A track and a Tier B
track is the autopilot (PX4's position/velocity controllers, estimator and SIH dynamics), not the
mission logic. Vehicles arm and hold zero velocity in offboard `arm_lead_s` before their release time (PX4 needs ~4 s
from the arm command to lift-off). Landing uses PX4's own LAND mode at the final waypoint.

Frames: PX4 local NED with its origin where the instance booted; the slot is mapped to the mission's
pad, so ENU = pad + (east, north, -down).

Clock: PX4 SIH runs in lockstep at `speed_factor` x real time. The plant clock is instance 0's
simulation time (MAVLink odometry time_usec); other instances are aligned to it once, when they
connect. Telemetry samples carry that clock.

Needs: a PX4-Autopilot build (`make px4_sitl_default`), `pip install mavsdk`. Docker: service `px4`.
"""
from __future__ import annotations

import asyncio
import math
import os
import queue
import shutil
import subprocess
import threading
import time
from typing import Any
from pathlib import Path

import numpy as np

from ..missions import Mission
from ..sim import SimParams, _guidance, follow
from ..vehicle import VehicleParams
from .telemetry import Plant, Telemetry


def px4_root() -> Path:
    for c in (os.environ.get("PX4_ROOT"), "/opt/px4", str(Path.home() / "px4")):
        if c and (Path(c) / "build/px4_sitl_default/bin/px4").exists():
            return Path(c)
    raise FileNotFoundError("PX4 SITL build not found: set PX4_ROOT to a PX4-Autopilot tree built with "
                            "`make px4_sitl_default` (Docker: service px4)")


REARM_MAX_ALT_M = 1.0     # disarmed this close to the pad and never airborne: re-arm, do not give up
REARM_TRIES = 3
HEARTBEAT_S = 30.0
NO_ARM_S = 30.0           # released this long ago and PX4 never reported armed: the vehicle is not going anywhere
NO_LIFTOFF_S = 90.0       # armed and released this long ago but never above LIFTOFF_ALT_M: it did not take off
LIFTOFF_ALT_M = 2.0
DISARM_LANDED_S = 5.0     # disarmed this long, low, and PX4 still says in-air: it has landed (or crashed) there
LOST_MIN_ALT_M = 3.0      # a disarm higher than this above the pad is a loss, not a touchdown


def tilt_deg(roll_deg: float, pitch_deg: float) -> float:
    """Angle between the vehicle's up axis and vertical, from its roll and pitch."""
    c = math.cos(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def save_px4_logs(workdir, dest, max_mb: float = 60.0) -> list[str]:
    """Copy each instance's console log and flight log (.ulg) out of the work directory, which is lost when a
    container ends: they are the evidence when a vehicle does not take off or is disarmed. Returns the files written."""
    import shutil
    wd, out = Path(workdir), Path(dest) / "px4_logs"
    done: list[str] = []
    for inst in sorted(wd.glob("instance_*")):
        files = [inst / "out.log", *sorted(inst.glob("log/**/*.ulg"))]
        for f in files:
            if f.is_file() and f.stat().st_size <= max_mb * 1e6:
                out.mkdir(parents=True, exist_ok=True)
                name = f"{inst.name}_{f.name}" if f.name == "out.log" else f"{inst.name}_{f.parent.name}_{f.name}"
                shutil.copyfile(f, out / name)
                done.append(name)
    return done


def lean_enu(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Unit thrust direction in ENU from PX4's attitude (NED, ZYX Euler angles): straight up when level, leaning
    towards the direction the vehicle is being pushed to. It is what the viewer needs to draw the vehicle tilted."""
    r, p, y = (math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg))
    zn = math.cos(y) * math.sin(p) * math.cos(r) + math.sin(y) * math.sin(r)       # body z axis (down) in NED
    ze = math.sin(y) * math.sin(p) * math.cos(r) - math.cos(y) * math.sin(r)
    return np.array([-ze, -zn, math.cos(p) * math.cos(r)])


def tilt_summary(samples) -> dict:
    """{vid: {"samples", "p50", "p95", "max"}} of tilt (deg) from (t, vid, tilt) samples taken while flying.
    A vehicle that leans into a steady wind shows it here even when its position tracking stays perfect."""
    out: dict[int, dict] = {}
    for vid in sorted({int(v) for _, v, _ in samples}):
        a = np.array([x for _, v, x in samples if int(v) == vid and x is not None], float)
        if a.size:
            out[vid] = {"samples": int(a.size), "p50": round(float(np.percentile(a, 50)), 2),
                        "p95": round(float(np.percentile(a, 95)), 2), "max": round(float(a.max()), 2)}
    return out


class Px4Plant(Plant):
    name = "px4"

    def __init__(self, n: int, vp: VehicleParams, sp: SimParams, speed_factor: float = 1.0,
                 rate_hz: float = 10.0, setpoint_hz: float = 20.0, workdir: str | os.PathLike = "/tmp/px4_twin",
                 model: str = "sihsim_quadx", launch: bool = True, arm_lead_s: float = 4.0, log=print,
                 start: bool = True, faults=()):
        self.n, self.vp, self.sp = n, vp, sp
        # Mid-flight faults on the autopilot, fired once when the plant clock passes `t` on vehicle `vid`:
        #   {"kind": "slow", "vid": 1, "t": 100, "v_xy_max": 6}     MPC_XY_VEL_MAX drops (degraded motor or battery)
        #   {"kind": "motor_off", "vid": 1, "t": 100, "motor": 1}   PX4 failure injection: motor 1 stops
        self.faults = [dict(f) for f in faults]
        self.fault_log: list = []
        self.lost: list = []                       # vehicles PX4 disarmed in the air
        self.beat: dict[int, float] = {}
        self.tilt: list = []                           # (t, vid, tilt deg) while flying
        self.speed, self.rate_hz, self.sp_hz = speed_factor, rate_hz, setpoint_hz
        self.workdir, self.model, self.log = Path(workdir), model, log
        self.arm_lead = arm_lead_s                     # arm and hold in offboard this long before release (spool-up)
        self.procs: list[subprocess.Popen] = []
        self.q: queue.Queue = queue.Queue()
        self.missions: dict[int, Mission] = {}
        self.route_ver = np.zeros(n, int)
        self.state = ["idle"] * n                      # idle | waiting | flying | landed | cancelled
        self.clock_off = [None] * n                    # instance sim time - plant time
        self.t_plant = 0.0
        self.t_end = math.inf
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.err: list = []
        self.track: list = []                          # (t, vid, x, y, z) at telemetry rate: the Tier B "truth"
        self.origin: dict[int, tuple] = {}             # ENU of each instance's local NED origin
        self.last_pos: dict[int, np.ndarray] = {}
        self.external_clock = False                    # True: t_plant comes from the simulator (Gazebo), not PX4
        self.keep_streams = True                       # keep a landed vehicle's telemetry (SIH: instance 0 is the clock)
        self.launch_flag = launch
        if start:
            self._start()

    def _start(self):
        if self.launch_flag:
            self._launch()
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self._run_loop, daemon=True)
        self.thread.start()
        if not self.ready.wait(180):
            self.close()
            raise TimeoutError(f"PX4 instances not ready: {self.err}")

    # ------------------------------------------------------------------ processes
    def _launch(self):
        root = px4_root()
        try:
            subprocess.run(["pkill", "-x", "px4"], check=False)       # stale instances from an aborted run
            time.sleep(1.0)
        except FileNotFoundError:
            pass
        env = os.environ | {"PX4_SIM_MODEL": self.model, "PX4_SIM_SPEED_FACTOR": f"{self.speed:g}", "HEADLESS": "1"}
        for k in range(self.n):
            wd = self.workdir / f"instance_{k}"
            shutil.rmtree(wd, ignore_errors=True)
            wd.mkdir(parents=True)
            self.procs.append(subprocess.Popen(
                [str(root / "build/px4_sitl_default/bin/px4"), "-i", str(k), "-d",
                 str(root / "build/px4_sitl_default/etc")], cwd=wd, env=env,
                stdout=open(wd / "out.log", "w"), stderr=subprocess.STDOUT))

    def close(self):
        try:
            self.loop.call_soon_threadsafe(self.loop.stop)
        except RuntimeError:
            pass
        for p in self.procs:
            p.terminate()
        for p in self.procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()

    # ------------------------------------------------------------------ plant API (twin thread)
    def now(self):
        with self.lock:
            return self.t_plant

    def advance(self) -> bool:
        time.sleep(self.sp.dt / self.speed)            # the twin ticks on the plant clock
        if self.err:
            raise RuntimeError(f"PX4 plant: {self.err}")
        with self.lock:
            done = all(s in ("landed", "cancelled", "idle", "lost") for s in self.state)
            return not (done and self.t_plant >= self.t_end)

    def poll(self):
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                return out

    def dispatch(self, vid, mission):
        with self.lock:
            self.missions[vid] = mission
            self.route_ver[vid] += 1
            self.state[vid] = "waiting"

    def set_route(self, vid, mission):
        with self.lock:
            self.missions[vid] = mission
            self.route_ver[vid] += 1

    def cancel(self, vid):
        with self.lock:
            if self.state[vid] in ("idle", "waiting"):
                self.state[vid] = "cancelled"

    def truth(self):
        return {}

    # ------------------------------------------------------------------ MAVSDK side (asyncio thread)
    def _run_loop(self):
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._main())
        except Exception as e:  # noqa: BLE001
            self.err.append(repr(e))
            self.ready.set()

    async def _connect(self, k: int):
        """MAVSDK link to instance k (offboard port 14540 + k), once it is healthy enough to arm."""
        from mavsdk import System
        d = System(port=50051 + k)
        await d.connect(system_address=f"udpin://0.0.0.0:{14540 + k}")
        async for s in d.core.connection_state():
            if s.is_connected:
                break
        t0, last = time.time(), time.time()
        async for h in d.telemetry.health():
            if h.is_local_position_ok and h.is_home_position_ok and h.is_armable:
                break
            if time.time() - last >= 15.0:
                last = time.time()
                self.log(f"PX4 plant: vehicle {k} not yet armable after {time.time() - t0:.0f} s "
                         f"(local position {h.is_local_position_ok}, home {h.is_home_position_ok}, armable {h.is_armable})")
        await d.telemetry.set_rate_position_velocity_ned(self.rate_hz)
        await d.telemetry.set_rate_odometry(self.rate_hz)
        try:
            await d.telemetry.set_rate_attitude_euler(self.rate_hz)
        except Exception:  # noqa: BLE001 - older MAVSDK: the tilt statistic is simply left out
            pass
        await self._set_speed_limits(d, k)
        await self._prepare_faults(d, k)
        return d

    async def _set_speed_limits(self, d, k: int):
        """Give the autopilot the vehicle limits the planner assumes (PX4 defaults: 12 m/s, 3 m/s^2).

        Only parameters that differ from the x500 defaults are written, so a default-speed run is untouched.
        Without this a faster `vehicle:` section (e.g. configs/tier_a_fast.yaml) is silently capped by PX4.
        """
        dflt = VehicleParams()
        wanted = (("MPC_XY_VEL_MAX", self.vp.v_xy_max, dflt.v_xy_max),
                  ("MPC_ACC_HOR", self.vp.a_xy_max, dflt.a_xy_max),
                  ("MPC_ACC_HOR_MAX", max(self.vp.a_xy_max, 5.0), 5.0),
                  ("MPC_Z_VEL_MAX_UP", self.vp.v_up_max, dflt.v_up_max),
                  ("MPC_Z_VEL_MAX_DN", self.vp.v_down_max, dflt.v_down_max))
        for name, val, default in wanted:
            if abs(val - default) < 1e-9:
                continue
            try:
                await d.param.set_param_float(name, float(val))
                got = await d.param.get_param_float(name)
                if abs(got - val) > 1e-3:
                    raise RuntimeError(f"read back {got}")
                self.log(f"PX4 plant: vehicle {k} {name} = {val:g}")
            except Exception as e:  # noqa: BLE001
                self.log(f"PX4 plant: WARNING vehicle {k} could not set {name} = {val:g} ({e!r}); "
                         f"PX4 will cap speed at its own limit")

    async def _prepare_faults(self, d, k: int):
        """Failure injection must be switched on in the autopilot before the flight that will use it."""
        if not any(f["kind"] == "motor_off" and int(f.get("vid", 0)) == k for f in self.faults):
            return
        for name, val in (("SYS_FAILURE_EN", 1), ("CA_FAILURE_MODE", 1)):
            try:
                await d.param.set_param_int(name, val)
                got = await d.param.get_param_int(name)
                if got != val:
                    raise RuntimeError(f"read back {got}")
                self.log(f"PX4 plant: vehicle {k} {name} = {val}")
            except Exception as e:  # noqa: BLE001
                self.log(f"PX4 plant: WARNING vehicle {k} could not set {name} = {val} ({e!r}); "
                         f"the motor fault may be refused")

    async def _fire_faults(self, d, k: int, t: float):
        for f in [f for f in self.faults if int(f.get("vid", 0)) == k and f["t"] <= t]:
            self.faults.remove(f)
            rec = {"t": round(t, 2), "vid": k} | {a: b for a, b in f.items() if a not in ("t", "vid")}
            try:
                if f["kind"] == "slow":
                    await d.param.set_param_float("MPC_XY_VEL_MAX", float(f["v_xy_max"]))
                elif f["kind"] == "motor_off":
                    from mavsdk.failure import FailureType, FailureUnit
                    await d.failure.inject(FailureUnit.SYSTEM_MOTOR, FailureType.OFF, int(f.get("motor", 1)))
                else:
                    raise ValueError(f"unknown fault kind {f['kind']!r}")
                rec["ok"] = True
                self.log(f"PX4 plant: t={t:7.1f}  FAULT {f['kind']} on vehicle {k} {rec}")
            except Exception as e:  # noqa: BLE001
                rec |= {"ok": False, "error": repr(e)}
                self.log(f"PX4 plant: t={t:7.1f}  FAULT {f['kind']} on vehicle {k} REFUSED: {e!r}")
            self.fault_log.append(rec)

    async def _main(self):
        systems = [await self._connect(k) for k in range(self.n)]
        self.ready.set()
        self.log(f"PX4 plant: {self.n} instance(s) ready, speed x{self.speed:g}")
        await asyncio.gather(*(self._vehicle(k, d) for k, d in enumerate(systems)))

    async def _vehicle(self, k: int, d):
        from mavsdk.offboard import VelocityNedYaw
        latest: dict[str, Any] = {"pv": None, "t": None, "in_air": False, "tilt": None, "armed": False, "was_armed": False, "was_air": False, "lean": None}

        async def odo():
            async for o in d.telemetry.odometry():
                ts = o.time_usec / 1e6
                with self.lock:
                    if self.clock_off[k] is None:
                        self.clock_off[k] = ts - (self.t_plant if (k or self.external_clock) else 0.0)
                    latest["t"] = ts - self.clock_off[k]
                    if k == 0 and not self.external_clock:
                        self.t_plant = latest["t"]

        async def pvs():
            async for pv in d.telemetry.position_velocity_ned():
                latest["pv"] = pv

        async def air():
            async for a in d.telemetry.in_air():
                latest["in_air"] = a
                latest["was_air"] = latest["was_air"] or bool(a)

        async def arm_stream():
            try:
                async for a in d.telemetry.armed():
                    latest["armed"] = bool(a)
                    latest["was_armed"] = latest["was_armed"] or bool(a)
            except Exception:  # noqa: BLE001 - no armed stream: a vehicle can then not be declared lost
                pass

        async def att():
            try:
                async for a in d.telemetry.attitude_euler():
                    latest["tilt"] = tilt_deg(a.roll_deg, a.pitch_deg)
                    latest["lean"] = lean_enu(a.roll_deg, a.pitch_deg, a.yaw_deg)
            except Exception:  # noqa: BLE001 - no attitude stream: no tilt statistic
                pass

        tasks = [asyncio.ensure_future(f()) for f in (odo, pvs, air, att, arm_stream)]
        while latest["t"] is None or latest["pv"] is None:
            await asyncio.sleep(0.05)
        # wait for a mission and its release time
        while True:
            with self.lock:
                st, m = self.state[k], self.missions.get(k)
            if st == "cancelled":
                await self._end_streams(tasks)                            # SIH: keep the clock running
                return
            if st == "waiting" and m is not None and latest["t"] >= m.release_t - self.arm_lead:
                break
            await asyncio.sleep(0.05)
        await d.action.arm()                                   # pre-flight: arm, hold zero velocity until release
        await d.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
        await d.offboard.start()
        while latest["t"] < m.release_t:
            await d.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
            await asyncio.sleep(0.05 / self.speed)

        def enu():
            pv = latest["pv"]
            pad = self.origin[k]
            return (np.array([pad[0] + pv.position.east_m, pad[1] + pv.position.north_m, pad[2] - pv.position.down_m]),
                    np.array([pv.velocity.east_m_s, pv.velocity.north_m_s, -pv.velocity.down_m_s]))

        with self.lock:
            pad = tuple(self.missions[k].meta.get("pad", self.missions[k].meta["start"]))
            o = self.origin.setdefault(k, pad)             # SIH: the instance is wherever its mission starts
            if math.dist(o[:2], pad[:2]) > 1.0:
                self.log(f"PX4 plant: vehicle {k} stands at {o[:2]}, its plan starts at {pad[:2]} "
                         f"({math.dist(o[:2], pad[:2]):.1f} m): expect a conformance alert at take-off")
            self.state[k] = "flying"
            ver = self.route_ver[k]
            m = self.missions[k]
        wi, hold_until = 0, -1.0
        rearms = 0
        period = 1.0 / self.sp_hz / self.speed
        last_tx = -1.0
        while True:
            with self.lock:
                if self.route_ver[k] != ver:                   # replanned by the twin
                    ver, m = self.route_ver[k], self.missions[k]
                    wi, hold_until = 0, -1.0
            t = latest["t"]
            p, v = enu()
            if self._disarmed_in_air(latest, p, pad):
                if (not latest["was_air"] and p[2] - pad[2] < REARM_MAX_ALT_M and rearms < REARM_TRIES):
                    # PX4 auto-disarms a vehicle that waits on the pad too long: arm it again and go on
                    rearms += 1
                    self.log(f"PX4 plant: vehicle {k} disarmed on the pad at t={t:.1f} s, re-arming ({rearms}/{REARM_TRIES})")
                    try:
                        await d.action.arm()
                        await d.offboard.set_velocity_ned(VelocityNedYaw(0, 0, 0, 0))
                        await d.offboard.start()
                        latest["armed"] = True
                        await asyncio.sleep(0.5)                # let the armed stream catch up
                        continue
                    except Exception as e:  # noqa: BLE001
                        self.log(f"PX4 plant: vehicle {k} re-arm failed: {e}")
                why = ("disarmed in flight (failsafe or fault)" if latest["was_air"] else
                       "disarmed on the pad before take-off, re-arm denied" if rearms else
                       "disarmed on the pad before take-off")
                await self._lose(k, t, p, wi, ver, why, m)
                await self._end_streams(tasks)
                return
            self._beat(k, t, p, latest, "flying", wi)
            if not latest["was_air"]:
                stall = self._stalled_on_pad(latest, t, m.release_t, p[2] - pad[2])
                if stall:
                    await self._lose(k, t, p, wi, ver, stall, m)
                    await self._end_streams(tasks)
                    return
            if self.faults:
                await self._fire_faults(d, k, t)
            wi, hold_until, _adv = follow(m, wi, hold_until, p, t, self.sp)
            if wi >= len(m.waypoints) or (wi == len(m.waypoints) - 1 and m.waypoints[-1].tag == "land"
                                         and math.hypot(p[0] - m.waypoints[-1].x, p[1] - m.waypoints[-1].y) < 1.5
                                         and p[2] - m.waypoints[-1].z < 3.0):
                break
            w = m.waypoints[wi]
            cmd = _guidance(p, (w.x, w.y, w.z), self.vp)
            await self._call(k, "velocity setpoint", d.offboard.set_velocity_ned(VelocityNedYaw(cmd[1], cmd[0], -cmd[2], 0.0)), 5.0)
            if t - last_tx >= 1.0 / self.rate_hz - 1e-6:
                last_tx = t
                self.q.put(Telemetry(k, t, p, v, "flying", wi, hold_until, int(ver), latest["lean"]))
                self.track.append((t, k, *p))
                self.tilt.append((t, k, latest["tilt"]))
                self.last_pos[k] = p
            await asyncio.sleep(period)
        # final approach: PX4 LAND mode
        await self._call(k, "offboard stop", d.offboard.stop())
        await self._call(k, "land command", d.action.land())
        off_since = None
        while latest["in_air"]:
            p, v = enu()
            t = latest["t"]
            self._beat(k, t, p, latest, "landing", len(m.waypoints) - 1)
            if latest["was_armed"] and not latest["armed"]:
                off_since = t if off_since is None else off_since
                if t - off_since >= DISARM_LANDED_S and p[2] - pad[2] <= LOST_MIN_ALT_M:
                    self.log(f"PX4 plant: vehicle {k} disarmed {t - off_since:.0f} s ago {p[2] - pad[2]:.1f} m above its pad "
                             "while PX4 still reports in-air: treating it as landed")
                    break
            if self._disarmed_in_air(latest, p, pad, landing=True):
                await self._lose(k, t, p, len(m.waypoints) - 1, ver, "disarmed during landing", m)
                await self._end_streams(tasks)
                return
            if t - last_tx >= 1.0 / self.rate_hz - 1e-6:
                last_tx = t
                self.q.put(Telemetry(k, t, p, v, "flying", len(m.waypoints) - 1, -1.0, int(ver), latest["lean"]))
                self.track.append((t, k, *p))
                self.tilt.append((t, k, latest["tilt"]))
                self.last_pos[k] = p
            await asyncio.sleep(period)
        p, v = enu()
        self.q.put(Telemetry(k, latest["t"], p, np.zeros(3), "landed", len(m.waypoints), -1.0, int(ver)))
        with self.lock:
            self.state[k] = "landed"
            self.last_pos[k] = p
        await self._end_streams(tasks)

    async def _call(self, k, what, coro, timeout=10.0):
        """A MAVSDK call that must not freeze the vehicle's loop: on a time-out or an error, log it and go on."""
        try:
            return await asyncio.wait_for(coro, timeout)
        except Exception as e:  # noqa: BLE001
            self.log(f"PX4 plant: vehicle {k} {what} failed ({type(e).__name__}: {e})")
            return None

    def _beat(self, k, t, p, latest, phase, wi):
        """One status line per vehicle every HEARTBEAT_S of plant time: where each vehicle's loop is."""
        if t - self.beat.get(k, -1e9) >= HEARTBEAT_S:
            self.beat[k] = t
            self.log(f"PX4 plant: t={t:7.1f} vehicle {k} {phase} wp {wi} alt {p[2] - self.origin[k][2]:5.1f} m "
                     f"armed={latest['armed']} in_air={latest['in_air']}")

    @staticmethod
    def _stalled_on_pad(latest, t, t_release, alt) -> str | None:
        """Why a released vehicle will never fly, or None. Not armed long after release, or armed but never off the
        ground: the plant would otherwise count it as flying until the run's time limit."""
        age = t - t_release
        if not latest["was_armed"] and age > NO_ARM_S:
            return f"never armed ({age:.0f} s after release)"
        if latest["was_armed"] and not latest["was_air"] and alt < LIFTOFF_ALT_M and age > NO_LIFTOFF_S:
            return f"did not take off ({age:.0f} s after release)"
        return None

    @staticmethod
    def _disarmed_in_air(latest, p, pad, landing=False) -> bool:
        """Before the final approach a disarm is always a loss (a failsafe, a crash), at any height: nothing in
        the mission disarms the vehicle. During the landing, PX4 disarms at touchdown, so only a disarm well
        above the pad counts."""
        if not (latest["was_armed"] and not latest["armed"]):
            return False
        return (p[2] - pad[2] > LOST_MIN_ALT_M) if landing else True

    async def _lose(self, k, t, p, wi, ver, reason, m):
        """Report the vehicle lost (terminal) and stop waiting for it: the other vehicles carry on."""
        self.q.put(Telemetry(k, t, p, np.zeros(3), "lost", wi, -1.0, int(ver)))
        with self.lock:
            self.state[k] = "lost"
            self.last_pos[k] = p
            self.lost.append({"vid": k, "t": round(float(t), 2), "pos": [round(float(x), 1) for x in p],
                              "wp_idx": int(wi), "of": len(m.waypoints), "reason": reason})
        self.log(f"PX4 plant: vehicle {k} LOST at t={t:.1f} s, {p[2]:.0f} m up, waypoint {wi}/{len(m.waypoints)}: {reason}")

    async def _end_streams(self, tasks):
        """SIH: keep the telemetry streams alive, instance 0's odometry is the plant clock for everyone.
        Gazebo: the clock is the world's, so a finished vehicle's streams stop (and the instance is removed)."""
        if self.keep_streams:
            await asyncio.gather(*tasks, return_exceptions=True)
            return
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
