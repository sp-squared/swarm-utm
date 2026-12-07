"""Non-cooperative intruders: generation, invisibility to Remote ID, vision-only detection, metrics."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.metrics import summarise  # noqa: E402
from swarm_sim.missions import RoutingParams, Waypoint, Mission, generate_intruders  # noqa: E402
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
