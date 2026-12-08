"""Vision sensor model (swarm_sim/sensing.py): recall-by-range bins, latency, tracker, ORCA integration."""
import dataclasses
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.orca import OrcaParams, OrcaPolicy  # noqa: E402
from swarm_sim.sensing import BENCH, LAT_U, VisionParams, VisionSensor  # noqa: E402
from swarm_sim.vehicle import KinematicFleet, VehicleParams  # noqa: E402

# Deterministic test sensor: every visible target is detected every frame, latency one sim step.
PERFECT = VisionParams(recall=(1.0,) * 5, latency_ms=(100.0, 100.0, 100.0, 100.0),
                       frame_period_s=0.1, px_noise=0.0, seed=7)


def _fleet(positions, velocities=None):
    fleet = KinematicFleet(len(positions), VehicleParams(), positions)
    fleet.on[:] = True
    if velocities is not None:
        fleet.vel[:] = velocities
    return fleet


def _run_sensor(sensor, fleet, t_end, dt=0.1):
    t = 0.0
    while t <= t_end + 1e-9:
        fleet.t = t
        sensor.update(fleet, t)
        t += dt


# ------------------------------------------------------------------ bench parameterisation
def test_every_bench_row_builds():
    for (model, precision), row in BENCH.items():
        s = VisionSensor(VisionParams(model=model, precision=precision))
        assert abs(s.period - 1.0 / row["fps"]) < 1e-9
        assert len(s.recall) == 5 and all(0.0 <= r <= 1.0 for r in s.recall)


def test_detection_probability_follows_the_recall_bins():
    """yolo26n int8, default 30 deg camera: f_px = 320/tan(15) ~ 1194 px."""
    s = VisionSensor(VisionParams())                       # default row: yolo26n int8
    f = s.f_px * s.p.target_size_m                         # apparent px * range
    for area_edge, bin_idx in [(16.0, 0), (32.0, 1), (64.0, 2), (128.0, 3)]:
        below = f / (area_edge - 1e-3)                     # apparent area just under the edge
        above = f / (area_edge + 1e-3)
        assert s.detection_probability(below) == s.recall[bin_idx]
        assert s.detection_probability(above) == s.recall[bin_idx + 1]
    assert s.detection_probability(1.0) == s.recall[4]     # closest range: >=128^2 bin


def test_latency_quantile_passes_through_measured_percentiles():
    s = VisionSensor(VisionParams())                       # (64.5, 81.4, 121.3, 320.9) ms
    assert np.isclose(np.interp(0.5, LAT_U, s._lat_l), 0.0645)
    assert np.isclose(np.interp(0.95, LAT_U, s._lat_l), 0.0814)
    assert np.isclose(np.interp(1.0, LAT_U, s._lat_l), 0.3209)
    assert np.interp(0.0, LAT_U, s._lat_l) > 0.0


# ------------------------------------------------------------------ perception
def test_fov_and_range_gate_detection():
    """Forward 30 deg camera on an observer flying +x: a target ahead is tracked, one behind and
    one out of range are not."""
    fleet = _fleet([(0, 0, 60), (50, 0, 60), (-50, 0, 60), (0, 300, 60)],
                   [(10, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0)])
    s = VisionSensor(dataclasses.replace(PERFECT, coverage_deg=30.0))
    _run_sensor(s, fleet, 1.0)
    seen = {j for j, _, _ in s.neighbours(0)}
    assert 1 in seen and 2 not in seen and 3 not in seen


def test_track_confirms_after_confirm_frames_and_coasts():
    p = VisionParams(recall=(1.0,) * 5, latency_ms=(100.0,) * 4, frame_period_s=0.1,
                     confirm_frames=3, coast_frames=2, px_noise=0.0, seed=7)
    fleet = _fleet([(0, 0, 60), (40, 0, 60)], [(10, 0, 0), (0, 0, 0)])
    s = VisionSensor(p)
    _run_sensor(s, fleet, 0.15)                            # at most 2 frames: not confirmed yet
    assert s.neighbours(0) == []
    _run_sensor(s, fleet, 1.0)                             # confirmed and delivered by now
    nb = s.neighbours(0)
    assert len(nb) == 1 and nb[0][0] == 1
    assert np.allclose(nb[0][1], fleet.pos[1])
    fleet.pos[1] = (40, 300, 60)                           # leaves the FOV: coast 2 frames, then drop
    _run_sensor(s, fleet, 1.5)
    assert s.neighbours(0) == []
    assert s.stats["tracks_dropped"] >= 1


def test_zero_recall_detects_nothing():
    p = VisionParams(recall=(0.0,) * 5, latency_ms=(100.0,) * 4, frame_period_s=0.1, seed=7)
    fleet = _fleet([(0, 0, 60), (40, 0, 60)], [(10, 0, 0), (0, 0, 0)])
    s = VisionSensor(p)
    _run_sensor(s, fleet, 2.0)
    assert s.neighbours(0) == [] and s.stats["detections"] == 0


def test_delivered_position_lags_by_latency():
    """Target moving 10 m/s, latency 0.5 s: the reported position trails ~5 m behind."""
    p = VisionParams(recall=(1.0,) * 5, latency_ms=(500.0,) * 4, frame_period_s=0.1,
                     confirm_frames=1, px_noise=0.0, seed=7)
    fleet = _fleet([(0, 0, 60), (50, 0, 60)], [(0, 0, 0), (10, 0, 0)])
    s = VisionSensor(p)
    t = 0.0
    while t <= 2.0:
        fleet.pos[1, 0] = 50.0 + 10.0 * t                  # move directly; fleet.step would decay v
        fleet.t = t
        s.update(fleet, t)
        t += 0.1
    nb = s.neighbours(0)
    assert len(nb) == 1
    assert 3.0 < fleet.pos[1, 0] - nb[0][1][0] < 7.0       # 5 m nominal lag, one frame of slack
    assert abs(nb[0][2][0] - 10.0) < 3.0                   # smoothed finite-difference velocity


def test_false_positives_do_not_confirm():
    p = VisionParams(recall=(0.0,) * 5, latency_ms=(50.0,) * 4, frame_period_s=0.1,
                     false_positives_per_frame=2.0, confirm_frames=2, seed=7)
    fleet = _fleet([(0, 0, 60)], [(10, 0, 0)])
    s = VisionSensor(p)
    _run_sensor(s, fleet, 2.0)
    assert s.stats["false_positives"] > 0
    assert s.neighbours(0) == []                           # single-frame ghosts never confirm


def test_same_seed_reproduces():
    fleets = [_fleet([(0, 0, 60), (40, 5, 60), (80, -5, 60)],
                     [(10, 0, 0), (-8, 1, 0), (-6, -1, 0)]) for _ in range(2)]
    stats = []
    for fleet in fleets:
        s = VisionSensor(VisionParams(seed=3))
        _run_sensor(s, fleet, 2.0)
        stats.append(s.stats_dict())
    assert stats[0] == stats[1]


# ------------------------------------------------------------------ ORCA integration
def test_orca_with_vision_separates_head_on():
    """Head-on pair at cruise, camera-only world (no Remote ID); the sensor still separates them."""
    vp = VehicleParams()
    fleet = _fleet([(-300.0, 0.0, 60.0), (300.0, 0.0, 60.0)])
    goals = [(300.0, 0.0, 60.0), (-300.0, 0.0, 60.0)]
    pol = OrcaPolicy(OrcaParams(broadcast_rid=False), 0.1, sensor=VisionSensor(PERFECT))
    ids = np.arange(2)
    dmin = np.inf
    for _ in range(900):
        d = np.asarray(goals) - fleet.pos
        sp = np.linalg.norm(d[:, :2], axis=1, keepdims=True)
        desired = np.zeros((2, 3))
        desired[:, :2] = d[:, :2] / np.maximum(sp, 1e-9) * np.minimum(vp.cruise_xy, sp)
        fleet.command_velocity(ids, pol.adjust(fleet, ids, desired, {"priority": np.ones(2, int)}))
        fleet.step(0.1)
        dmin = min(dmin, float(np.hypot(*(fleet.pos[0, :2] - fleet.pos[1, :2]))))
    assert dmin >= 25.0                                    # LoS cylinder is 30 m; allow sensor lag
    info = pol.info()["sensor"]
    assert info["stats"]["confirmations"] >= 2 and info["stats"]["frames"] > 0


def test_orca_broadcast_path_unchanged_without_sensor():
    """No sensor: no camera runs, no sensor block in info() (milestone runs reproduce)."""
    pol = OrcaPolicy()
    assert pol.sensor is None and "sensor" not in pol.info()
    assert math.isclose(pol._share(0, 1, 0, 0, np.array([False, False])), 0.5)


# ------------------------------------------------------------------ confirmation-range statistic
def test_confirm_range_recorded_only_for_non_cooperative_targets():
    """Vehicle 0 sees a cooperative vehicle 1 (60 m) and a non-cooperative one 2 (90 m): only the latter's
    range at confirmation is recorded, and only when the policy has told the sensor who is cooperative."""
    def run(coop):
        fleet = _fleet([(0, 0, 60), (60, 0, 60), (0, 90, 60)])
        s = VisionSensor(PERFECT)
        s.coop = coop
        _run_sensor(s, fleet, 1.0)
        return s.stats_dict()

    st = run(np.array([True, True, False]))
    assert st["confirmations"] > 0
    assert st["confirm_ranges_nc"] > 0
    # vehicle 1 (cooperative) is at 60 m from vehicle 0; the non-cooperative targets are 90 m from vehicle 0
    # and 108.2 m from vehicle 1: never 60 m
    assert all(r > 85.0 for r in st["confirm_ranges_nc_m"])
    assert run(None)["confirm_ranges_nc"] == 0              # not told who is cooperative: nothing recorded
