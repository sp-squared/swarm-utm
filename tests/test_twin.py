"""Digital twin (milestone 4.5): state estimation, conformance, calibration, incremental scheduling,
simulation hooks, logging, and a short closed-loop run against the Tier A plant.

The PX4 plant test runs only with RUN_PX4=1 and a PX4 SITL build (PX4_ROOT); the verified audit test only
with the checker library built."""
import copy
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.intents import (Box4, IntentParams, inflate_ref, separated_dev_ref,  # noqa: E402
                               separated_hv_matrix)
from swarm_sim.missions import Mission, RoutingParams, Waypoint, generate_missions  # noqa: E402
from swarm_sim.osm import Airspace  # noqa: E402
from swarm_sim.scheduler import FcfsScheduler, SchedulerParams  # noqa: E402
from swarm_sim.sim import SimParams, Simulation  # noqa: E402
from swarm_sim.twin.core import DigitalTwin, TwinParams, score_los_predictions  # noqa: E402
from swarm_sim.twin.log import TwinLog, read_log  # noqa: E402
from swarm_sim.twin.state import ConformanceMonitor, SpeedCalibrator, TwinState  # noqa: E402
from swarm_sim.twin.telemetry import PlantParams, ReplayPlant, Telemetry, TierAPlant  # noqa: E402
from swarm_sim.vehicle import KinematicFleet, VehicleParams  # noqa: E402

WORLD = ROOT / "data/worlds/mini_town/airspace.json"


@pytest.fixture(scope="module")
def air():
    if not WORLD.exists():
        pytest.skip("mini_town world not built (scripts/osm_to_world.py)")
    return Airspace.load(WORLD)


def _z(vid, t, pos, vel=(0, 0, 0), state="flying", wp=1, hold=-1.0, ver=1):
    return Telemetry(vid, t, np.array(pos, float), np.array(vel, float), state, wp, hold, ver)


# ------------------------------------------------------------------ state estimation
def test_state_filter_tracks_and_compensates_latency():
    st = TwinState()
    rng = np.random.default_rng(0)
    for k in range(50):
        t = k * 0.2
        st.ingest(_z(1, t, [10 * t + rng.normal(0, 0.7), rng.normal(0, 0.7), 50], [10, 0, 0]))
    est = st.estimate(1, 9.8 + 0.25)                            # 0.25 s link latency
    assert abs(est[0] - 10 * 10.05) < 1.5 and abs(est[1]) < 1.5


def test_state_ignores_progress_of_a_stale_route():
    st = TwinState()
    st.ingest(_z(3, 0.0, [0, 0, 50], wp=4))
    st.rerouted(3)                                              # twin replanned: version 2, waypoint 0
    st.ingest(_z(3, 0.2, [1, 0, 50], wp=5, ver=1))              # late sample from the old route
    assert st.tracks[3].wp_idx == 0 and st.tracks[3].route_ver == 2
    assert abs(st.tracks[3].pos[0] - 0.5) < 1e-9                # position is still used
    st.ingest(_z(3, 0.4, [2, 0, 50], wp=1, ver=2))
    assert st.tracks[3].wp_idx == 1


# ------------------------------------------------------------------ conformance
def test_conformance_monitor_confirms_and_recovers():
    mon = ConformanceMonitor(confirm_s=1.0, clear_s=1.0)
    mon.set_intents(0, [Box4(0, 0, 0, 100, -10, 10, 40, 60, 0, 100, "en_route")])
    assert mon.check(0, np.array([50, 0, 50]), 1.0) is None
    assert mon.check(0, np.array([150, 0, 50]), 2.0) is None    # one miss: not yet
    a = mon.check(0, np.array([150, 0, 50]), 3.1)
    assert a["event"] == "nonconforming" and a["phase"] == "en_route"
    assert mon.check(0, np.array([50, 0, 50]), 4.0) is None
    assert mon.check(0, np.array([50, 0, 50]), 5.1)["event"] == "conforming"
    a = None
    for t in (101.0, 102.5):                                    # past the time window: "late"
        a = mon.check(0, np.array([50, 0, 50]), t) or a
    assert a["event"] == "nonconforming" and a["phase"] == "late"
    s = mon.summary()
    assert s["samples"] == 7 and 0 < s["rate"] < 1


# ------------------------------------------------------------------ calibration
def test_speed_calibrator_finds_slower_fleet_and_degraded_vehicle():
    from swarm_sim.twin.state import Track
    cal = SpeedCalibrator(VehicleParams(), min_samples=10)
    a, b = (0, 0, 70), (400, 0, 70)

    def feed(vid, v, n):
        for k in range(n):
            cal.observe(Track(k, np.array([200.0, 0, 70]), np.array([v, 0, 0]), "flying", 1, -1), a, b, vid=vid)

    feed(9, 4.0, 40)                                             # one degraded vehicle alone: no fleet update
    assert cal.maybe_update(50.0) is None and abs(cal.vehicle_speed(9) - 4.0) < 1e-9
    for vid in range(3):
        feed(vid, 8.5, 15)
    vp = cal.maybe_update(100.0)                                 # 3 of 4 vehicles at 8.5: fleet 8.5
    assert vp is not None and abs(vp.cruise_xy - 8.5) < 0.1 and vp.v_xy_max == vp.cruise_xy
    assert cal.vehicle_speed(42) is None
    assert cal.maybe_update(130.0) is None                       # no drift left


# ------------------------------------------------------------------ Theorem 3 (Python reference)
def test_inflate_and_dev_reference_match_theorem3_form():
    a, b = (0, 10, 0, 10, 0, 10, 0, 10), (15, 20, 0, 10, 0, 10, 0, 10)
    assert inflate_ref(a, 2, 1, 3) == (-2, 12, -2, 12, -1, 11, -3, 13)
    assert separated_dev_ref(a, b, 1, 100, 2, 0, 0) and not separated_dev_ref(a, b, 1, 100, 3, 0, 0)
    # sepHV_inflate_iff: widened boxes separated  <=>  nominal gaps h + 2 eh / v + 2 ev / time 2 dt
    rng = np.random.default_rng(3)
    for _ in range(2000):
        x = tuple(int(v) for v in np.sort(rng.integers(-500, 500, (4, 2)), axis=1).ravel())
        y = tuple(int(v) for v in np.sort(rng.integers(-500, 500, (4, 2)), axis=1).ravel())
        h, v, eh, ev, dt = (int(q) for q in rng.integers(0, 100, 5))
        gaps = (x[7] + 2 * dt < y[6] or y[7] + 2 * dt < x[6] or x[1] + h + 2 * eh <= y[0] or y[1] + h + 2 * eh <= x[0]
                or x[3] + h + 2 * eh <= y[2] or y[3] + h + 2 * eh <= x[2] or x[5] + v + 2 * ev <= y[4]
                or y[5] + v + 2 * ev <= x[4])
        assert separated_dev_ref(x, y, h, v, eh, ev, dt) == gaps


# ------------------------------------------------------------------ simulation hooks
def test_fleet_speed_cap_is_identity_when_unset_and_limits_when_set():
    f = KinematicFleet(2, VehicleParams())
    f.on[:] = True
    f.command_velocity(np.array([0, 1]), np.array([[20.0, 0, 0], [20.0, 0, 0]]))
    assert np.allclose(f.cmd[:, 0], 12.0)
    f.v_cap[1] = 4.0
    f.command_velocity(np.array([0, 1]), np.array([[20.0, 0, 0], [20.0, 0, 0]]))
    assert np.allclose(f.cmd[:, 0], [12.0, 4.0])


def _delivery(x0, y0, x1, y1, t=0.0, mid=0):
    wps = [Waypoint(x0, y0, 55, tag="climb"), Waypoint(x1, y1, 55, tag="cruise"),
           Waypoint(x1, y1, 5, 5, "drop"), Waypoint(x1, y1, 70, tag="climb"),
           Waypoint(x0, y0, 70, tag="cruise"), Waypoint(x0, y0, 0, tag="land")]
    return Mission(mid, "delivery", 1, t, "h", 0, wps, {"start": [x0, y0, 0.0]})


def test_simulation_dispatch_set_route_cancel_and_fork(air):
    m0, m1 = _delivery(0, 0, 300, 0), _delivery(0, 50, -300, 50, mid=1)
    a, b = copy.deepcopy(m0), copy.deepcopy(m1)
    a.release_t = b.release_t = math.inf
    sim = Simulation(air, [a, b], VehicleParams(), SimParams(duration_s=0, max_extra_s=600), None, monitors=False)
    m0.release_t = 1.0
    sim.dispatch(0, m0)
    sim.cancel(1)
    for _ in range(300):
        sim.step()
    assert sim.state[0] == "flying" and sim.state[1] == "cancelled"
    p = sim.fleet.pos[0].copy()
    r = copy.deepcopy(m0)
    r.waypoints = [Waypoint(p[0], p[1], 55, 0, "cruise"), Waypoint(p[0], p[1], 0, tag="land")]
    r.meta = dict(r.meta) | {"start": p.tolist()}
    sim.set_route(0, r)                                         # replan: land where it is
    fork = Simulation.from_state(air, [r], VehicleParams(), sim.sp, None, sim.fleet.t, sim.fleet.pos[:1],
                                 sim.fleet.vel[:1], np.array(["flying"], dtype=object), np.zeros(1, int), np.full(1, -1.0))
    while sim.step():
        pass
    while fork.step():
        pass
    assert sim.state[0] == "landed" and fork.state[0] == "landed"
    assert np.hypot(*(sim.fleet.pos[0, :2] - p[:2])) < 15
    assert np.allclose(sim.fleet.pos[0], fork.fleet.pos[0], atol=1e-9)    # same model, same state: same future


# ------------------------------------------------------------------ incremental scheduler
def test_incremental_admit_withdraw_replan(air):
    sch = FcfsScheduler(air, params=SchedulerParams(max_delay_s=300))
    a = _delivery(-300, 0, 300, 0, 0.0, 0)
    b = _delivery(300, 20, -300, 20, 0.0, 1)                    # head-on on the same layer
    b.waypoints[0].z = b.waypoints[1].z = 55
    va, da, ba = sch.admit(a)
    vb, db, bb = sch.admit(b)
    assert da.status == "accepted" and db.status == "accepted" and (db.ground_delay_s > 0 or db.bump_out > 0)
    assert int((~separated_hv_matrix(ba, bb, sch.h_mm, sch.v_mm)).sum()) == 0
    n = len(sch.acc)
    sch.withdraw(1)
    assert len(sch.acc) == n - len(bb) and set(sch.owner.tolist()) == {0}
    sch.register(1, bb)
    # replan flight 0 from mid-air: certified against flight 1's boxes, old boxes replaced
    m = copy.deepcopy(va)
    m.waypoints = m.waypoints[1:]
    m.meta = dict(m.meta) | {"start": [0.0, 0.0, 55.0], "pad": [-300, 0, 0]}
    v, status, hover, boxes = sch.replan(0, m, now=40.0, max_hover_s=120.0)
    assert status in ("replanned", "contingent")
    if status == "replanned":
        assert sch.conflicts_of(0, boxes) == 0
    assert (sch.owner == 0).sum() == len(boxes)
    sch.prune(1e6)
    assert len(sch.acc) == 0


# ------------------------------------------------------------------ log
def test_twin_log_roundtrip(tmp_path):
    log = TwinLog(tmp_path / "x")
    log.write("/twin/alert", 1.5, {"vid": 3, "event": "nonconforming"})
    log.write("/twin/state", 2.0, {"vehicles": {}})
    log.close()
    rows = list(read_log(log.file))
    assert [r[0] for r in rows] == ["/twin/alert", "/twin/state"] and rows[0][1] == 1.5 and rows[0][2]["vid"] == 3
    assert [r[0] for r in read_log(log.file, ["/twin/state"])] == ["/twin/state"]


def test_score_los_predictions():
    preds = [{"t": 100.0, "los": [{"a": 2, "b": 1, "t_onset": 130.0}]},                    # pair order is irrelevant
             {"t": 110.0, "los": [{"a": 1, "b": 2, "t_onset": 128.0}, {"a": 3, "b": 4, "t_onset": 150.0}]}]
    events = [{"a": 1, "b": 2, "t_start": 129.0, "terminal": False}, {"a": 5, "b": 6, "t_start": 200.0, "terminal": False},
              {"a": 7, "b": 8, "t_start": 50.0, "terminal": True}]
    s = score_los_predictions(preds, events)
    assert s["actual_en_route"] == 2 and s["recall_any_lead"] == 0.5 and s["lead_s_median"] == 29.0
    assert s["predicted_events"] == 2 and s["precision"] == 0.5 and s["recall_lead_30s"] == 0.0


# ------------------------------------------------------------------ closed loop
@pytest.fixture(scope="module")
def short_twin(air, tmp_path_factory):
    rp, ip, vp = RoutingParams(), IntentParams(), VehicleParams()
    sp = SimParams(duration_s=600, max_extra_s=900)
    req = generate_missions(air, {"delivery": 60, "emergency": 4, "inspection": 8}, 600, 4, rp)
    pp = PlantParams(vehicle={"v_xy_max": 8.5}, faults=({"t": 200, "nth_flying": 0, "v_xy_max": 4.0},), seed=1)
    plant = TierAPlant(air, req, vp, sp, None, pp)
    out = tmp_path_factory.mktemp("twin")
    log = TwinLog(out / "twin_log")
    tw = DigitalTwin(air, plant, req, FcfsScheduler(air, vp, ip, rp), vp, ip, sp, lambda dt: None,
                     TwinParams(predict_every_s=20), None, log, echo=lambda *_: None)
    rep = tw.run(sp.duration_s + sp.max_extra_s)
    log.close()
    return tw, rep, plant, log.file, req


def test_closed_loop_twin(short_twin):
    tw, rep, plant, _, req = short_twin
    res = plant.sim.result()
    flown = sum(d["status"] != "rejected" for d in tw.decisions)
    assert len(tw.decisions) == len(req) and sum(s["state"] == "landed" for s in res.status) == flown
    assert rep["conformance"]["rate"] > 0.98
    up = [u for u in rep["calibration"]["updates"] if "cruise_xy" in u]
    assert up and abs(up[0]["cruise_xy"] - 8.5) < 0.2                      # learned the plant's true limit
    faulty = plant.fault_log[0]["vid"]
    assert any(r["vid"] == faulty and r["vehicle_cruise_xy"] and r["vehicle_cruise_xy"] < 5 for r in tw.replans)
    assert rep["prediction"]["position_error_m"]["60s"]["median"] < 3.0
    for v in tw.intent_versions:                                             # every version closed, every vid known
        assert v["valid_to"] is not None and v["valid_from"] <= v["valid_to"]


def test_replay_shadow_mode_reproduces_telemetry(short_twin, air):
    tw, rep, _, logfile, req = short_twin
    frames, n = {}, 0
    for _t, _tt, msg in read_log(logfile, ["/twin/telemetry"]):
        for s in msg["samples"]:
            n += 1
            frames.setdefault(s["t"], []).append(Telemetry(s["vid"], s["t"], np.array(s["pos"]), np.array(s["vel"]),
                                                           s["state"], s["wp_idx"], s["hold_until"], s["route_ver"]))
    plant = ReplayPlant(sorted(frames.items()), 0.1)
    got = 0
    while plant.advance():
        got += len(plant.poll())
    got += len(plant.poll())
    assert got == n and n > 1000


def test_verified_audit_of_twin_run(short_twin, tmp_path):
    try:
        from runtime.utm_checker import CheckerUnavailable, VerifiedChecker
        VerifiedChecker()
    except (ImportError, CheckerUnavailable, OSError) as e:
        pytest.skip(f"verified checker not built: {e}")
    tw, rep, plant, _, _ = short_twin
    res = plant.sim.result()
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    np.savez_compressed(run_dir / "truth.npz", times=res.times, tracks=res.tracks)
    (run_dir / "events.json").write_text(json.dumps({"los": res.los_events}))
    (run_dir / "intents.json").write_text(json.dumps({"versions": tw.intent_versions}))
    r = subprocess.run([sys.executable, str(ROOT / "scripts/audit_twin.py"), str(run_dir)], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    a = json.loads((run_dir / "audit.json").read_text())
    assert a["claims"]["violations"] == 0 and a["los"]["counterexample_samples"] == 0
    assert a["claims"]["concurrent_pairs_with_certified_claim"] > 10


def test_px4_plant_writes_only_the_speed_limits_that_differ_from_px4_defaults():
    import asyncio
    from dataclasses import replace

    from swarm_sim.twin.px4 import Px4Plant
    from swarm_sim.vehicle import VehicleParams

    class FakeParam:
        def __init__(self):
            self.vals = {}

        async def set_param_float(self, name, v):
            self.vals[name] = v

        async def get_param_float(self, name):
            return self.vals[name]

    class FakeDrone:
        def __init__(self):
            self.param = FakeParam()

    def run(vp):
        plant = Px4Plant.__new__(Px4Plant)          # no PX4 needed: only _set_speed_limits is exercised
        plant.vp, plant.log = vp, lambda *_: None
        d = FakeDrone()
        asyncio.run(plant._set_speed_limits(d, 0))
        return d.param.vals

    assert run(VehicleParams()) == {}               # default x500: PX4 is left alone
    fast = run(replace(VehicleParams(), v_xy_max=20.0, cruise_xy=16.0, a_xy_max=4.0))
    assert fast == {"MPC_XY_VEL_MAX": 20.0, "MPC_ACC_HOR": 4.0}      # MPC_ACC_HOR_MAX stays at its default 5


def _fault_plant(faults):
    from swarm_sim.twin.px4 import Px4Plant
    plant = Px4Plant.__new__(Px4Plant)                  # no PX4 needed: only the fault hooks are exercised
    plant.vp, plant.log = VehicleParams(), lambda *_: None
    plant.faults, plant.fault_log = [dict(f) for f in faults], []
    return plant


class _FakeParam:
    def __init__(self):
        self.vals = {}

    async def set_param_float(self, name, v):
        self.vals[name] = v

    async def set_param_int(self, name, v):
        self.vals[name] = v

    async def get_param_int(self, name):
        return self.vals[name]


class _FakeFlightDrone:
    def __init__(self):
        self.param = _FakeParam()


def test_slow_fault_fires_once_on_the_right_vehicle_after_its_time():
    import asyncio
    plant = _fault_plant([{"kind": "slow", "vid": 1, "t": 100.0, "v_xy_max": 6.0}])
    d = _FakeFlightDrone()
    asyncio.run(plant._fire_faults(d, 0, 150.0))        # another vehicle: nothing
    asyncio.run(plant._fire_faults(d, 1, 99.0))         # too early: nothing
    assert d.param.vals == {} and plant.fault_log == []
    asyncio.run(plant._fire_faults(d, 1, 100.4))
    assert d.param.vals == {"MPC_XY_VEL_MAX": 6.0}
    assert plant.fault_log == [{"t": 100.4, "vid": 1, "kind": "slow", "v_xy_max": 6.0, "ok": True}]
    asyncio.run(plant._fire_faults(d, 1, 120.0))        # once only
    assert len(plant.fault_log) == 1 and plant.faults == []


def test_unknown_fault_is_logged_as_refused_not_raised():
    import asyncio
    plant = _fault_plant([{"kind": "gremlin", "vid": 0, "t": 1.0}])
    asyncio.run(plant._fire_faults(_FakeFlightDrone(), 0, 2.0))
    assert plant.fault_log[0]["ok"] is False and "gremlin" in plant.fault_log[0]["error"]


def test_motor_fault_switches_failure_injection_on_before_the_flight():
    import asyncio
    plant = _fault_plant([{"kind": "motor_off", "vid": 1, "t": 50.0}])
    d0, d1 = _FakeFlightDrone(), _FakeFlightDrone()
    asyncio.run(plant._prepare_faults(d0, 0))
    asyncio.run(plant._prepare_faults(d1, 1))
    assert d0.param.vals == {}                          # vehicle 0 has no motor fault: PX4 left alone
    assert d1.param.vals == {"SYS_FAILURE_EN": 1, "CA_FAILURE_MODE": 1}


def test_wind_runs_use_a_patched_copy_of_the_x500_models(tmp_path):
    import os

    from swarm_sim.twin.px4_gz import Px4GzPlant
    models = tmp_path / "px4models"
    (models / "x500_base").mkdir(parents=True)
    (models / "x500_base/model.sdf").write_text(
        '<sdf><model name="x500_base"><link name="base_link"><mass>2</mass></link></model></sdf>')
    (models / "x500").mkdir()
    (models / "x500/model.sdf").write_text('<sdf><model name="x500"><include><uri>model://x500_base</uri></include></model></sdf>')
    (models / "r1_rover").mkdir()
    (models / "r1_rover/model.sdf").write_text("<sdf/>")
    plant = Px4GzPlant.__new__(Px4GzPlant)
    plant.model, plant.wind, plant.workdir = "gz_x500", {"speed": 8.0}, tmp_path / "work"
    plant.gz_env = {"PX4_GZ_MODELS": str(models), "GZ_SIM_RESOURCE_PATH": str(models)}
    logs = []
    plant.log = logs.append
    plant.workdir.mkdir()
    plant._prepare_wind_models()
    patched = plant.workdir / "models_wind"
    assert "<enable_wind>true</enable_wind>" in (patched / "x500_base/model.sdf").read_text()
    assert not (patched / "r1_rover").exists()                              # only the vehicle's own models are copied
    assert "enable_wind" not in (models / "x500_base/model.sdf").read_text()   # PX4's files are untouched
    assert plant.gz_env["PX4_GZ_MODELS"] == str(patched)
    assert plant.gz_env["GZ_SIM_RESOURCE_PATH"].split(os.pathsep) == [str(patched), str(models)]
    # calm air: nothing is copied or changed
    calm = Px4GzPlant.__new__(Px4GzPlant)
    calm.wind, calm.gz_env = None, {"PX4_GZ_MODELS": str(models)}
    calm._prepare_wind_models()
    assert calm.gz_env == {"PX4_GZ_MODELS": str(models)}


def test_tilt_is_zero_level_and_summarised_per_vehicle():
    from swarm_sim.twin.px4 import tilt_deg, tilt_summary
    assert tilt_deg(0.0, 0.0) == pytest.approx(0.0)
    assert tilt_deg(10.0, 0.0) == pytest.approx(10.0)
    assert tilt_deg(-10.0, 0.0) == pytest.approx(10.0)
    assert tilt_deg(10.0, 10.0) == pytest.approx(14.1, abs=0.05)          # tilts add roughly in quadrature
    samples = [(0.0, 0, 1.0), (1.0, 0, 3.0), (2.0, 0, 2.0), (0.0, 1, 10.0), (1.0, 1, None)]
    out = tilt_summary(samples)
    assert out[0] == {"samples": 3, "p50": 2.0, "p95": 2.9, "max": 3.0}
    assert out[1]["samples"] == 1 and out[1]["max"] == 10.0                # samples without attitude are skipped
    assert tilt_summary([]) == {}


def test_run_twin_rejects_a_malformed_fault_spec():
    r = subprocess.run([sys.executable, str(ROOT / "scripts/run_twin.py"), "--world", str(ROOT / "data/worlds/mini_town"),
                        "--plant", "px4gz", "--fault", "gremlin:1:2"], capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 2 and "expected slow" in r.stderr


@pytest.mark.skipif(os.environ.get("RUN_PX4") != "1", reason="set RUN_PX4=1 (needs a PX4 SITL build, PX4_ROOT)")
def test_px4_plant_flies_a_short_mission(air):  # pragma: no cover - integration
    from swarm_sim.twin.px4 import Px4Plant
    m = _delivery(0, 0, 60, 0, 2.0)
    m.waypoints[2] = Waypoint(60, 0, 20, 2, "drop")
    plant = Px4Plant(1, VehicleParams(), SimParams(), speed_factor=2)
    plant.t_end = 0.0                                           # advance() is False once everything has landed
    try:
        plant.dispatch(0, m)
        seen = []
        while plant.advance() and plant.now() < 400:
            seen += plant.poll()
        seen += plant.poll()
        assert any(z.state == "landed" for z in seen)
        assert max(z.pos[0] for z in seen) > 50
        t0 = plant.now()
        for _ in range(20):
            plant.advance()
        assert plant.now() > t0                                 # the clock keeps running after landing
    finally:
        plant.close()


# ------------------------------------------------------------------ lost vehicles
def test_px4_disarm_in_the_air_is_a_loss_but_a_touchdown_disarm_is_not():
    from swarm_sim.twin.px4 import Px4Plant
    pad = (0.0, 0.0, 10.0)
    armed = {"was_armed": True, "armed": True}
    gone = {"was_armed": True, "armed": False}
    never = {"was_armed": False, "armed": False}
    assert not Px4Plant._disarmed_in_air(armed, (0, 0, 60.0), pad)        # flying normally
    assert Px4Plant._disarmed_in_air(gone, (0, 0, 60.0), pad)             # failsafe in the air
    assert Px4Plant._disarmed_in_air(gone, (0, 0, 10.4), pad)             # disarmed before the approach: lost, even on the ground
    assert not Px4Plant._disarmed_in_air(gone, (0, 0, 10.4), pad, landing=True)   # touchdown disarm, at the pad
    assert Px4Plant._disarmed_in_air(gone, (0, 0, 60.0), pad, landing=True)
    assert not Px4Plant._disarmed_in_air(never, (0, 0, 60.0), pad)        # not armed yet (stream starts False)


def test_px4_plant_lose_marks_the_vehicle_terminal_and_ends_the_run():
    import asyncio
    import queue
    import threading

    from swarm_sim.twin.px4 import Px4Plant
    plant = Px4Plant.__new__(Px4Plant)
    plant.q, plant.lock, plant.log = queue.Queue(), threading.Lock(), lambda *_: None
    plant.state, plant.last_pos, plant.lost = ["flying", "landed"], {}, []
    from types import SimpleNamespace
    m = SimpleNamespace(waypoints=[object(), object()])
    asyncio.run(plant._lose(0, 123.4, np.array([5.0, 6.0, 40.0]), 1, 2, "disarmed in flight", m))
    z = plant.poll()[0]
    assert z.state == "lost" and z.vid == 0 and plant.state[0] == "lost"
    assert plant.lost == [{"vid": 0, "t": 123.4, "pos": [5.0, 6.0, 40.0], "wp_idx": 1, "of": 2, "reason": "disarmed in flight"}]
    plant.sp, plant.speed, plant.err, plant.t_plant, plant.t_end = SimParams(dt=0.001), 1.0, None, 200.0, 100.0
    assert plant.advance() is False                                      # a lost vehicle no longer holds the run open


def test_twin_withdraws_a_lost_vehicle_and_carries_on(air, tmp_path):
    rp, ip, vp = RoutingParams(), IntentParams(), VehicleParams()
    sp = SimParams(duration_s=600, max_extra_s=900)
    req = generate_missions(air, {"delivery": 60, "emergency": 4, "inspection": 8}, 600, 4, rp)
    plant = TierAPlant(air, req, vp, sp, None, PlantParams(seed=1))
    lost: set[int] = set()
    real_poll = plant.poll

    def poll():
        out = []
        for z in real_poll():
            if z.vid in lost:
                continue                                                  # a lost vehicle sends nothing more
            if not lost and z.state == "flying" and z.t > 120 and float(np.linalg.norm(z.vel)) > 1.0:
                lost.add(z.vid)
                z = Telemetry(z.vid, z.t, z.pos, z.vel * 0, "lost", z.wp_idx, -1.0, z.route_ver)
            out.append(z)
        return out
    plant.poll = poll                                                     # type: ignore[method-assign]
    log = TwinLog(tmp_path / "twin_log")
    tw = DigitalTwin(air, plant, req, FcfsScheduler(air, vp, ip, rp), vp, ip, sp, lambda dt: None,
                     TwinParams(predict_every_s=20), None, log, echo=lambda *_: None)
    rep = tw.run(sp.duration_s + sp.max_extra_s)
    log.close()
    (vid,) = lost
    assert tw.status[vid] == "lost" and [x["vid"] for x in rep["lost"]] == [vid]
    assert all(v["valid_to"] is not None for v in tw.intent_versions if v["vid"] == vid)
    assert sum(s == "landed" for s in tw.status.values()) >= 5            # the others carried on and landed
    assert [k for k, s in tw.status.items() if s == "lost"] == [vid]
    assert vid not in tw.state.flying()


def test_px4_plant_spots_a_released_vehicle_that_never_arms_or_never_lifts_off():
    from swarm_sim.twin.px4 import Px4Plant
    f = Px4Plant._stalled_on_pad
    never = {"was_armed": False, "was_air": False}
    armed = {"was_armed": True, "was_air": False}
    air_ = {"was_armed": True, "was_air": True}
    assert f(never, 120.0, 100.0, 0.0) is None                       # still within the arming allowance
    assert "never armed" in f(never, 140.0, 100.0, 0.0)
    assert f(armed, 150.0, 100.0, 0.0) is None                       # armed, still allowed to climb
    assert "did not take off" in f(armed, 200.0, 100.0, 0.5)
    assert f(armed, 200.0, 100.0, 30.0) is None                      # it is climbing
    assert f(air_, 400.0, 100.0, 0.0) is None                        # has flown: other checks apply


# ------------------------------------------------------------------ attitude for the viewer
def test_lean_enu_points_the_thrust_the_way_the_vehicle_is_pushed():
    from swarm_sim.twin.px4 import lean_enu
    assert np.allclose(lean_enu(0, 0, 0), [0, 0, 1])                       # level: straight up
    n = lean_enu(0, -20, 0)                                                # nose down, facing north: thrust leans north
    assert n[1] > 0.3 and abs(n[0]) < 1e-9 and abs(np.linalg.norm(n) - 1) < 1e-9
    e = lean_enu(0, -20, 90)                                               # nose down, facing east: leans east
    assert e[0] > 0.3 and abs(e[1]) < 1e-9
    r = lean_enu(20, 0, 0)                                                 # right wing down, facing north: leans east
    assert r[0] > 0.3 and abs(r[1]) < 1e-9


def test_attitude_reaches_the_cesium_frame():
    from swarm_sim.cesium.protocol import frame_msg
    from swarm_sim.viz.scene import Frame, Scene, VehicleView
    sc = Scene()
    sc.feed("/twin/telemetry", 10.0, {"samples": [{"vid": 3, "t": 10.0, "state": "flying", "lean": [0.0, 0.34, 0.94]}]})
    sc.feed("/twin/telemetry", 10.2, {"samples": [{"vid": 3, "t": 10.2, "state": "flying", "lean": [0.0, 0.34, 0.94]}]})
    sc.feed("/twin/state", 10.0, {"vehicles": {"3": {"pos": [0, 0, 30], "conforming": True}}})
    sc.feed("/twin/state", 11.0, {"vehicles": {"3": {"pos": [5, 0, 30], "conforming": True}}})
    f = sc.frame(10.1)
    assert 3 in f.lean and abs(f.lean[3][1] - 0.34) < 1e-6
    m = frame_msg(f)
    assert m["veh"][0]["lean"][2] > 0.9
    plain = Frame(0.0, {1: VehicleView(1, np.zeros(3), np.zeros(3), True)})
    assert "lean" not in frame_msg(plain)["veh"][0]                       # Tier A runs have none: the page uses acceleration


def test_px4_logs_are_copied_out_of_the_work_directory(tmp_path):
    from swarm_sim.twin.px4 import save_px4_logs
    for k in (0, 1):
        d = tmp_path / "work" / f"instance_{k}"
        (d / "log" / "2026-12-10").mkdir(parents=True)
        (d / "out.log").write_text(f"console {k}")
        (d / "log" / "2026-12-10" / "16_59_27.ulg").write_bytes(b"ulg")
    done = save_px4_logs(tmp_path / "work", tmp_path / "run")
    assert sorted(done) == ["instance_0_2026-12-10_16_59_27.ulg", "instance_0_out.log",
                            "instance_1_2026-12-10_16_59_27.ulg", "instance_1_out.log"]
    assert (tmp_path / "run" / "px4_logs" / "instance_1_out.log").read_text() == "console 1"
    assert save_px4_logs(tmp_path / "nothing", tmp_path / "run2") == []
