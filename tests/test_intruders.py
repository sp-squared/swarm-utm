"""Non-cooperative intruders: generation, invisibility to Remote ID, vision-only detection, metrics."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.metrics import summarise  # noqa: E402
from swarm_sim.missions import Waypoint, Mission, generate_intruders  # noqa: E402
from swarm_sim.orca import OrcaParams, OrcaPolicy  # noqa: E402
from swarm_sim.osm import read_osm  # noqa: E402
from swarm_sim.sensing import VisionParams, VisionSensor  # noqa: E402
from swarm_sim.sim import SimParams, run  # noqa: E402
from swarm_sim.vehicle import KinematicFleet, VehicleParams  # noqa: E402

OSM = ROOT / "tests/fixtures/mini_town.osm"
HUBS = [{"name": "west_depot", "x": -230, "y": -120, "pads": 6}, {"name": "east_depot", "x": 255, "y": 255, "pads": 4}]

PERFECT = VisionParams(recall=(1.0,) * 5, latency_ms=(100.0,) * 4, frame_period_s=0.1,
                       px_noise=0.0, seed=7)


@pytest.fixture(scope="module")
def air():
    return read_osm(OSM, hubs=HUBS)


# ------------------------------------------------------------------ generation
def test_intruders_are_noncooperative_straight_crossings(air):
    missions = generate_intruders(air, 60, 1800, seed=5)
    assert len(missions) > 5
    xmin, ymin, xmax, ymax = air.bounds
    for m in missions:
        assert not m.cooperative and m.kind == "intruder"
        assert len(m.waypoints) == 1                    # straight crossing at constant altitude
        s, w = m.meta["start"], m.waypoints[0]
        assert s[2] == w.z >= 25.0
        edge = lambda p: min(abs(p[0] - xmin), abs(p[0] - xmax), abs(p[1] - ymin), abs(p[1] - ymax))
        assert edge(s) <= 5.0 and edge((w.x, w.y)) <= 5.0
        assert math.dist(s[:2], (w.x, w.y)) >= 0.5 * max(xmax - xmin, ymax - ymin)
    again = generate_intruders(air, 60, 1800, seed=5)
    assert [m.meta["start"] for m in missions] == [m.meta["start"] for m in again]   # deterministic


def test_intruder_zero_rate_gives_nothing(air):
    assert generate_intruders(air, 0, 1800, seed=5) == []


# ------------------------------------------------------------------ policy behavior
def _fly_head_on(coop, policy, steps=900):
    """Vehicle 0 (-300,0) vs vehicle 1 (+300,0), head-on at the same altitude; returns min distance."""
    vp = VehicleParams()
    fleet = KinematicFleet(2, vp, [(-300.0, 0.0, 60.0), (300.0, 0.0, 60.0)])
    fleet.on[:] = True
    goals = [(300.0, 0.0, 60.0), (-300.0, 0.0, 60.0)]
    ids = np.arange(2)
    dmin = np.inf
    for _ in range(steps):
        d = np.asarray(goals) - fleet.pos
        sp = np.linalg.norm(d[:, :2], axis=1, keepdims=True)
        desired = np.zeros((2, 3))
        desired[:, :2] = d[:, :2] / np.maximum(sp, 1e-9) * np.minimum(vp.cruise_xy, sp)
        ctx = {"priority": np.ones(2, int), "cooperative": np.asarray(coop, bool)}
        fleet.command_velocity(ids, policy.adjust(fleet, ids, desired, ctx))
        fleet.step(0.1)
        dmin = min(dmin, float(np.hypot(*(fleet.pos[0, :2] - fleet.pos[1, :2]))))
    return dmin


def test_broadcast_neither_controls_nor_sees_intruder():
    """Cooperative vehicle with Remote ID only: the intruder is invisible and nobody separates."""
    dmin = _fly_head_on([True, False], OrcaPolicy())
    assert dmin < 5.0                                     # they fly straight through each other


def test_intruder_is_not_controlled():
    """The intruder's own command passes through unmodified even when ORCA would dodge."""
    fleet = KinematicFleet(2, VehicleParams(), [(-50.0, 0.0, 60.0), (50.0, 0.0, 60.0)])
    fleet.on[:] = True
    desired = np.array([[10.0, 0.0, 0.0], [-10.0, 0.0, 0.0]])
    ctx = {"priority": np.ones(2, int), "cooperative": np.array([True, False])}
    out = OrcaPolicy().adjust(fleet, np.arange(2), desired, ctx)
    assert np.allclose(out[1], desired[1])                # intruder: untouched
    assert np.allclose(out[0], desired[0])                # cooperative: intruder invisible to Remote ID


def test_vision_detects_intruder_and_takes_full_share(air):
    """With a camera, the cooperative vehicle alone keeps the pair separated (intruder never dodges)."""
    pol = OrcaPolicy(OrcaParams(), 0.1, sensor=VisionSensor(PERFECT))
    dmin = _fly_head_on([True, False], pol)
    assert dmin >= 25.0                                   # LoS cylinder is 30 m; allow sensor lag
    assert pol.sensor.stats["confirmations"] >= 1         # the intruder was camera-tracked


def test_vision_only_world_uses_camera_for_cooperative_targets():
    """broadcast_rid=False: even a cooperative target comes through the camera, 50/50 share."""
    pol = OrcaPolicy(OrcaParams(broadcast_rid=False), 0.1, sensor=VisionSensor(PERFECT))
    dmin = _fly_head_on([True, True], pol)
    assert dmin >= 25.0                                   # both camera-tracked, both dodge


def test_mixed_world_prefers_remote_id_for_cooperative_target():
    """broadcast_rid=True with a cooperative target: truth via Remote ID, no camera track consumed."""
    sensor = VisionSensor(PERFECT)
    pol = OrcaPolicy(OrcaParams(), 0.1, sensor=sensor)
    dmin = _fly_head_on([True, True], pol)
    assert dmin >= 29.0                                   # perfect truth, like the broadcast baseline


# ------------------------------------------------------------------ descent inhibit
def _descend_scenario(params, steps=400, intruder_xy=(0.0, 0.0)):
    """Vehicle 0 descends vertically from 55 m to a drop at 5 m; an intruder holds at 40 m,
    `intruder_xy` offset from the column. Returns (fleet, policy, breached_before)."""
    fleet = KinematicFleet(2, VehicleParams(),
                           [(0.0, 0.0, 55.0), (intruder_xy[0], intruder_xy[1], 40.0)])
    fleet.on[:] = True
    pol = OrcaPolicy(params, 0.1, sensor=VisionSensor(PERFECT))
    legs = {"leg_a": np.array([[0.0, 0.0, 55.0], [0.0, 0.0, 0.0]]),
            "leg_b": np.array([[0.0, 0.0, 5.0], [0.0, 0.0, 0.0]]),
            "priority": np.ones(2, int), "cooperative": np.array([True, False])}
    breached_at = None
    for step in range(steps):
        t = step * 0.1
        desired = np.array([[0.0, 0.0, -1.5], [0.0, 0.0, 0.0]])
        fleet.command_velocity(np.arange(2), pol.adjust(fleet, np.arange(2), desired, legs))
        fleet.step(0.1)
        h = float(np.hypot(*(fleet.pos[0, :2] - fleet.pos[1, :2])))
        v = abs(fleet.pos[0, 2] - fleet.pos[1, 2])
        if breached_at is None and h < 30.0 and v < 10.0:
            breached_at = t
    return fleet, pol, breached_at


def test_descent_inhibit_holds_then_forces():
    """Threat parked in the descent column: the hold keeps vertical separation until the bounded
    hold expires, then the vehicle descends anyway (and eventually breaches — a recorded,
    deliberate trade)."""
    p = OrcaParams(descend_inhibit=True, inhibit_max_s=8.0)
    fleet, pol, breached_at = _descend_scenario(p, steps=250)
    assert pol.stats["descent_inhibited"] > 0
    assert pol.stats["descent_forced"] > 0
    assert breached_at is None or breached_at > 7.0       # held clear while the hold lasted


def test_descent_inhibit_off_breaches_immediately():
    """Same geometry without the inhibit: the descent flies straight into the threat's altitude."""
    _, pol, breached_at = _descend_scenario(OrcaParams(), steps=250)
    assert pol.stats["descent_inhibited"] == 0
    assert breached_at is not None and breached_at < 6.0


def test_descent_transit_when_already_in_the_band():
    """Threat parked 3 m below the current altitude: holding would park the vehicle in loss of
    separation, so the policy transits (keeps descending) instead."""
    p = OrcaParams(descend_inhibit=True, inhibit_max_s=8.0)
    fleet = KinematicFleet(2, VehicleParams(), [(0.0, 0.0, 55.0), (0.0, 0.0, 52.0)])
    fleet.on[:] = True
    pol = OrcaPolicy(p, 0.1, sensor=VisionSensor(PERFECT))
    legs = {"leg_a": np.array([[0.0, 0.0, 55.0], [0.0, 0.0, 0.0]]),
            "leg_b": np.array([[0.0, 0.0, 5.0], [0.0, 0.0, 0.0]]),
            "priority": np.ones(2, int), "cooperative": np.array([True, False])}
    for _ in range(100):
        desired = np.array([[0.0, 0.0, -1.5], [0.0, 0.0, 0.0]])
        fleet.command_velocity(np.arange(2), pol.adjust(fleet, np.arange(2), desired, legs))
        fleet.step(0.1)
    assert pol.stats["descent_transit"] > 0
    assert pol.stats["descent_inhibited"] == 0
    assert fleet.pos[0, 2] < 55.0 - 5.0                  # it kept descending through the band


def test_descent_inhibit_ignores_clear_corridor():
    """Threat 100 m to the side: outside the conflict radius, so the descent proceeds."""
    p = OrcaParams(descend_inhibit=True)
    fleet, pol, breached_at = _descend_scenario(p, steps=250, intruder_xy=(100.0, 0.0))
    assert pol.stats["descent_inhibited"] == 0
    assert fleet.pos[0, 2] < 20.0                         # it did descend
    assert breached_at is None


# ------------------------------------------------------------------ vertical escape
def _escape_scenario(params, coop, steps=900, threat_dz=0.0):
    """Vehicle 0 (-300,0,60) vs intruder (+300,0,60+threat_dz), head-on with corridor legs along
    the x-line, so the corridor caps the horizontal dodge at 15 m (< the 35 m conflict radius).
    Returns (fleet, policy, dz_at_pass): the vertical gap on every step with h < 30 m."""
    vp = VehicleParams()
    fleet = KinematicFleet(2, vp, [(-300.0, 0.0, 60.0), (300.0, 0.0, 60.0 + threat_dz)])
    fleet.on[:] = True
    goals = [(300.0, 0.0, 60.0), (-300.0, 0.0, 60.0 + threat_dz)]
    pol = OrcaPolicy(params, 0.1, sensor=VisionSensor(PERFECT))
    legs = {"leg_a": np.array([[-300.0, 0.0, 60.0], [300.0, 0.0, 60.0 + threat_dz]]),
            "leg_b": np.array([[300.0, 0.0, 60.0], [-300.0, 0.0, 60.0 + threat_dz]]),
            "priority": np.ones(2, int), "cooperative": np.asarray(coop, bool)}
    dz_at_pass = []
    for _ in range(steps):
        d = np.asarray(goals) - fleet.pos
        sp = np.linalg.norm(d[:, :2], axis=1, keepdims=True)
        desired = np.zeros((2, 3))
        desired[:, :2] = d[:, :2] / np.maximum(sp, 1e-9) * np.minimum(vp.cruise_xy, sp)
        fleet.command_velocity(np.arange(2), pol.adjust(fleet, np.arange(2), desired, legs))
        fleet.step(0.1)
        h = float(np.hypot(*(fleet.pos[0, :2] - fleet.pos[1, :2])))
        if h < 30.0:
            dz_at_pass.append(abs(fleet.pos[0, 2] - fleet.pos[1, 2]))
    return fleet, pol, dz_at_pass


def test_vertical_escape_climbs_to_clear_altitude():
    """Co-altitude head-on intruder, dodge capped by the corridor: the escape climbs to the clear
    altitude, the pass keeps vertical separation, and the route resumes once the conflict clears."""
    fleet, pol, dz_at_pass = _escape_scenario(OrcaParams(vertical_escape=True), [True, False])
    assert pol.stats["escapes"] >= 1 and pol.stats["escape_steps"] > 0
    assert dz_at_pass and min(dz_at_pass) >= 10.0         # no loss of separation at the pass
    assert math.isnan(pol.escape_z[0])                    # conflict passed: escape ended


def test_vertical_escape_off_breaches_same_geometry():
    """Same geometry without the escape: the corridor-capped dodge cannot clear the cylinder."""
    _, pol, dz_at_pass = _escape_scenario(OrcaParams(), [True, False])
    assert pol.stats["escape_steps"] == 0
    assert dz_at_pass and min(dz_at_pass) < 10.0          # co-altitude pass: LoS


def test_vertical_escape_descends_when_threat_is_above():
    """Threat 5 m above inside the band: the escape picks descend (away from the threat's dz) and
    the floor permits, so separation is made vertically below the threat."""
    fleet, pol, dz_at_pass = _escape_scenario(OrcaParams(vertical_escape=True), [True, False],
                                              threat_dz=5.0)
    assert pol.stats["escapes"] >= 1 and pol.stats["escape_steps"] > 0
    assert fleet.pos[0, 2] < 55.0                         # it descended (target 60 - 13 = 47 m)
    assert dz_at_pass and min(dz_at_pass) >= 10.0


def test_vertical_escape_blocked_by_traffic_at_both_levels():
    """Threats parked at both candidate escape altitudes (73 m and 47 m) within the veto radius:
    neither direction is clear, so the escape is vetoed and counted, never activated."""
    vp = VehicleParams()
    fleet = KinematicFleet(4, vp, [(-30.0, 0.0, 60.0), (30.0, 0.0, 60.0),
                                   (0.0, 0.0, 73.0), (0.0, 0.0, 47.0)])
    fleet.on[:] = True
    pol = OrcaPolicy(OrcaParams(vertical_escape=True), 0.1, sensor=VisionSensor(PERFECT))
    goals = np.array([[30.0, 0.0, 60.0], [30.0, 0.0, 60.0], [0.0, 0.0, 73.0], [0.0, 0.0, 47.0]])
    legs = {"leg_a": np.array([[-30.0, 0.0, 60.0], [30.0, 0.0, 60.0], [0.0, 0.0, 73.0], [0.0, 0.0, 47.0]]),
            "leg_b": goals,
            "priority": np.ones(4, int), "cooperative": np.array([True, False, False, False])}
    for _ in range(100):
        desired = np.zeros((4, 3))
        desired[0, 0] = vp.cruise_xy
        fleet.command_velocity(np.arange(4), pol.adjust(fleet, np.arange(4), desired, legs))
        fleet.step(0.1)
    assert pol.stats["escape_blocked"] > 0
    assert pol.stats["escapes"] == 0
    assert math.isnan(pol.escape_z[0])


def test_vertical_escape_ignores_cooperative_conflicts():
    """Against cooperative traffic the escape never fires: both vehicles would escape away from
    each other, and the doubled displacement undoes the scheduler's separation (measured in the
    sweep: conformance 1.00 -> 0.94 on seed 1 and inhibit counters 4x higher, no gain)."""
    p = OrcaParams(vertical_escape=True)
    fleet, pol, _ = _escape_scenario(p, [True, True])
    assert pol.stats["escapes"] == 0 and pol.stats["escape_steps"] == 0
    fleet, pol, _ = _escape_scenario(p, [True, True], threat_dz=5.0)
    assert pol.stats["escapes"] == 0 and pol.stats["escape_steps"] == 0


# ------------------------------------------------------------------ end to end
def test_intruder_run_tags_los_events(air):
    """An intruder parked across a delivery corridor causes an intruder-tagged LoS event."""
    start = [-200.0, 0.0, 55.0]
    delivery = Mission(0, "delivery", 1, 0.0, "west_depot", 0,
                       [Waypoint(-200, 0, 55, tag="climb"), Waypoint(200, 0, 55, tag="cruise"),
                        Waypoint(200, 0, 5.0, 10.0, "drop"), Waypoint(200, 0, 55, tag="climb"),
                        Waypoint(-200, 0, 55, tag="cruise"), Waypoint(-200, 0, 0.0, tag="land")],
                       {"start": start})
    intruder = Mission(1, "intruder", 3, 0.0, "", -1,
                       [Waypoint(-190, 0, 55, 90.0, "cross")], {"start": [-190.0, 0.0, 55.0]},
                       cooperative=False)
    sp = SimParams(duration_s=60)
    res = run(air, [delivery, intruder], VehicleParams(), sp)
    assert res.los_events and all(e["intruder"] for e in res.los_events)
    met = summarise(res)
    assert met["by_kind"]["intruder"]["missions"] == 1
    assert met["los_events"]["en_route_intruder"] == len([e for e in res.los_events if not e["terminal"]])
