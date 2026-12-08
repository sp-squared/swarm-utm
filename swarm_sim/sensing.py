"""Vision-based neighbour sensing for the separation policy, parameterised by the Jetson
detection benchmark (docs/results/detect.md, methodology in docs/detect_bench.md).

The default ORCA neighbour model is perfect broadcast (Remote ID / ADS-B-like): every
vehicle sees every other vehicle within 250 m, with true position and velocity and no
latency. `VisionSensor` replaces that with a camera + detector + tracker model:

* **Frame cadence.** Each vehicle's camera produces a frame every `frame_period_s`
  (default: the measured mean rate of the chosen benchmark row, ~15 FPS for yolo26n —
  the only model that is anywhere near real time on the Orin Nano). Cameras are
  staggered, not synchronised.
* **Field of view.** `coverage_deg` is the horizontal coverage of the camera system: 360 (the
  default) models a multi-camera DAA array with no blind bearing; a smaller value models a single
  forward-looking camera pointed along the vehicle's horizontal velocity (last heading while
  hovering) — beware: a hard sideways dodge then turns the camera away from the threat, a real
  failure mode of body-fixed cameras. `hfov_deg` is the per-camera optics and sets the pixel
  density, i.e. how apparent size maps to range (below). There is no vertical FOV check: cruise
  layers separate traffic vertically anyway.
* **Detection probability vs range.** Apparent target size in pixels,
  `(f_px * target_size_m / range)` with `f_px = (ref_px / 2) / tan(hfov / 2)`, is binned
  exactly like the benchmark's recall table (<16^2, 16-32^2, 32-64^2, 64-128^2, >=128^2
  px^2), and the bin's measured recall is the per-frame Bernoulli detection probability.
  The recall numbers are zero-shot (COCO-pretrained models counting airplane/bird/kite
  as drone), so they are a floor, not a ceiling.
* **Latency.** A detection reaches the tracker output after a delay sampled from a
  piecewise-linear quantile through the measured end-to-end percentiles
  (p50 / p95 / p99 / max). The fat tail beyond p99 — the deadline misses that hurt a
  safety loop — is preserved by the max knot. Below p50 the quantile extends to
  0.75 * p50 at u = 0 (the pipeline floor: no frame was measured faster than ~45 ms).
* **Tracker.** ByteTrack-style: a track confirms after `confirm_frames` consecutive
  frames with a detection, coasts through `coast_frames` frames without one, and is
  dropped after that. Delivered positions carry noise `px_noise * range / f_px` metres
  per axis (pixel localisation error projected to metric); velocity is a smoothed finite
  difference of delivered positions (`vel_smooth` gain). A newly confirmed track reports
  zero velocity until a second delivery arrives.
* **False positives.** `false_positives_per_frame` Poisson single-frame ghost detections
  at random bearings/ranges in the FOV. With the default `confirm_frames = 2` they never
  confirm — the tracker filters them, as ByteTrack does.

Only confirmed tracks are handed to the policy, and only while the camera vehicle is
airborne. What the camera cannot know is also modelled: a vision-detected target has no
Remote ID priority and no stall state, so the policy treats it as equal priority
(50/50 ORCA share) and never grants it right of way.

Scope: Tier A (`OrcaPolicy(sensor=...)`). Twin prediction rollouts fork the fleet state
but not the sensor's, so vision sensing is not wired into the twin yet. Cost is one
O(n) vectorised sweep per camera frame, i.e. ~n * frame_rate * n per simulated second —
fine for tens of vehicles, heavy for the x10 stress fleet.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

import numpy as np

# Recall-table bin edges in apparent target area (px^2): <16^2 | 16-32^2 | 32-64^2 | 64-128^2 | >=128^2.
AREA_BINS = np.array([16.0, 32.0, 64.0, 128.0]) ** 2

# Measured rows of docs/results/detect.md (Jetson Orin Nano, end to end per frame).
# recall: detections/ground truth per area bin at the 0.25 operating threshold;
# latency_ms: p50, p95, p99, max; fps: sustained mean rate.
BENCH: dict[tuple[str, str], dict[str, Any]] = {
    ("yolo26n", "fp32"): {"recall": (45 / 277, 144 / 500, 101 / 620, 67 / 264, 85 / 531),
                          "latency_ms": (63.1, 79.6, 113.7, 208.2), "fps": 15.4},
    ("yolo26n", "int8"): {"recall": (23 / 277, 102 / 500, 88 / 620, 39 / 264, 48 / 531),
                          "latency_ms": (64.5, 81.4, 121.3, 320.9), "fps": 15.0},
    ("yolo26s", "fp32"): {"recall": (77 / 277, 179 / 500, 110 / 620, 76 / 264, 71 / 531),
                          "latency_ms": (153.5, 168.2, 184.2, 258.6), "fps": 6.5},
    ("yolo26s", "int8"): {"recall": (38 / 277, 107 / 500, 67 / 620, 75 / 264, 79 / 531),
                          "latency_ms": (120.3, 152.0, 201.4, 645.9), "fps": 8.1},
    ("rfdetr_nano", "fp32"): {"recall": (81 / 277, 182 / 500, 167 / 620, 96 / 264, 103 / 531),
                              "latency_ms": (221.7, 267.1, 333.4, 466.9), "fps": 4.4},
    ("rfdetr_nano", "int8"): {"recall": (56 / 277, 144 / 500, 124 / 620, 69 / 264, 46 / 531),
                              "latency_ms": (277.8, 346.6, 422.4, 666.1), "fps": 3.5},
}

# Quantile knots for the latency model: u in [0, .5, .95, .99, 1] maps to the measured
# (0.75*p50 floor, p50, p95, p99, max); piecewise linear in between.
LAT_U = (0.0, 0.5, 0.95, 0.99, 1.0)


@dataclass(frozen=True)
class VisionParams:
    model: str = "yolo26n"
    precision: str = "int8"        # yolo26n INT8: same latency as FP32, thermally stable sustained
    ref_px: int = 640              # bench recall bins are apparent pixels at this image width
    hfov_deg: float = 30.0         # per-camera optics; 30 deg puts the 16 px bin edge at ~34 m
    coverage_deg: float = 360.0    # horizontal coverage: 360 = camera array, < 360 = forward cone
                                   # pointed along the velocity
    target_size_m: float = 0.45    # characteristic drone size (diagonal), sets apparent px vs range
    frame_period_s: float = 0.0    # 0 -> 1 / measured FPS of the model+precision row
    confirm_frames: int = 2        # consecutive detections before a track is reported
    coast_frames: int = 5          # frames without a detection before a track is dropped
    px_noise: float = 3.0          # detection centre noise, px; metric noise = px_noise * range / f_px
    vel_smooth: float = 0.4        # gain of the finite-difference velocity estimate
    max_range_m: float = 250.0
    false_positives_per_frame: float = 0.0
    recall: tuple | None = None    # override the bench row (what-ifs, tests)
    latency_ms: tuple | None = None
    seed: int = 0


class VisionSensor:
    """Per-vehicle camera + detector + tracker. `update(fleet, t)` runs any frames that fell due
    (reading ground truth, which is what a sensor model is for); `neighbours(i)` returns the
    confirmed tracks vehicle i may act on: a list of (target index, perceived pos, perceived vel).
    Ghost tracks from false positives have negative indices."""

    def __init__(self, params: VisionParams = VisionParams()):
        p = self.p = params
        bench = BENCH[(p.model, p.precision)]
        self.recall = np.asarray(p.recall if p.recall is not None else bench["recall"], float)
        lat = np.asarray(p.latency_ms if p.latency_ms is not None else bench["latency_ms"], float)
        self._lat_l = np.array([0.75 * lat[0], lat[0], lat[1], lat[2], lat[3]]) / 1000.0
        self.period = p.frame_period_s or 1.0 / bench["fps"]
        self.f_px = (p.ref_px / 2.0) / math.tan(math.radians(p.hfov_deg / 2.0))
        self.half_cov = math.radians(min(p.coverage_deg, 360.0) / 2.0)
        self.rng = np.random.default_rng(p.seed)
        self.n = 0
        self.next_frame = np.zeros(0)
        self.heading = np.zeros(0)
        self.tracks: list[dict] = []
        self.pending: list[list] = []
        self._ghost = 0
        self.coop: Any = None      # per-target cooperative flags, set by the policy; None = not recorded
        self.stats: dict[str, Any] = {"frames": 0, "detections": 0, "false_positives": 0, "deliveries": 0,
                      "confirmations": 0, "tracks_dropped": 0, "first_detection_ranges": [],
                      "confirm_ranges_nc": []}

    def _ensure(self, n: int):
        if n <= self.n:
            return
        self.next_frame = np.concatenate([self.next_frame, self.rng.uniform(0, self.period, n - self.n)])
        self.heading = np.concatenate([self.heading, np.zeros(n - self.n)])
        self.tracks += [{} for _ in range(n - self.n)]
        self.pending += [[] for _ in range(n - self.n)]
        self.n = n

    # ------------------------------------------------------------------ perception cycle
    def update(self, fleet, t: float):
        """Run due camera frames and deliver due detections. Call once per policy tick."""
        self._ensure(len(fleet.pos))
        self._deliver(t)
        air = np.flatnonzero(fleet.on & (fleet.pos[:, 2] > 0.5))
        for i in air:
            if self.next_frame[i] < t - 2 * self.period:   # clock jump (rollout fork): resync
                self.next_frame[i] = t
            while self.next_frame[i] <= t:
                self._frame(fleet, t, int(i), air)
                self.next_frame[i] += self.period

    def _frame(self, fleet, t, i, air):
        p = self.p
        self.stats["frames"] += 1
        vxy = fleet.vel[i, :2]
        if np.hypot(vxy[0], vxy[1]) > 1.0:
            self.heading[i] = math.atan2(vxy[1], vxy[0])
        others = air[air != i]
        detected = set()
        if len(others):
            rel = fleet.pos[others, :2] - fleet.pos[i, :2]
            r = np.hypot(rel[:, 0], rel[:, 1])
            vis = r <= p.max_range_m                   # r == 0: threat directly above/below
            if p.coverage_deg < 360.0:
                ang = (np.arctan2(rel[:, 1], rel[:, 0]) - self.heading[i] + np.pi) % (2 * np.pi) - np.pi
                vis &= np.abs(ang) <= self.half_cov
            area = (self.f_px * p.target_size_m / np.maximum(r, 1e-6)) ** 2
            prob = np.where(vis, self.recall[np.minimum(np.searchsorted(AREA_BINS, area), len(self.recall) - 1)], 0.0)
            draw = self.rng.random(len(others))
            hit = np.flatnonzero(draw < prob)
            if len(hit):
                lat = np.interp(self.rng.random(len(hit)), LAT_U, self._lat_l)
                for h, l in zip(hit, lat):
                    j = int(others[h])
                    sigma = p.px_noise * r[h] / self.f_px
                    pos = fleet.pos[j] + self.rng.normal(0.0, sigma, 3)
                    self.pending[i].append((t + float(l), j, pos, t))
                    detected.add(j)
                self.stats["detections"] += len(hit)
        for _ in range(self.rng.poisson(p.false_positives_per_frame)):
            bearing = self.heading[i] + self.rng.uniform(-self.half_cov, self.half_cov)
            rr = self.rng.uniform(5.0, min(100.0, p.max_range_m))
            pos = fleet.pos[i] + np.array([rr * math.cos(bearing), rr * math.sin(bearing),
                                           self.rng.uniform(-5.0, 5.0)])
            self._ghost -= 1
            self.pending[i].append((t + float(np.interp(self.rng.random(), LAT_U, self._lat_l)),
                                    self._ghost, pos, t))
            detected.add(self._ghost)
            self.stats["false_positives"] += 1
        tr = self.tracks[i]
        for j in detected:
            if j not in tr:
                r0 = float(np.linalg.norm(fleet.pos[j, :2] - fleet.pos[i, :2])) if j >= 0 else 0.0
                tr[j] = {"hits": 0, "misses": 0, "confirmed": False,
                         "pos": None, "vel": np.zeros(3), "meas_t": -np.inf, "first_r": r0}
        for j in list(tr):
            if j in detected:
                tr[j]["hits"] += 1
                tr[j]["misses"] = 0
                if not tr[j]["confirmed"] and tr[j]["hits"] >= p.confirm_frames:
                    tr[j]["confirmed"] = True
                    self.stats["confirmations"] += 1
                    self.stats["first_detection_ranges"].append(tr[j]["first_r"])
                    if j >= 0 and self.coop is not None and j < len(self.coop) and not self.coop[j]:
                        # range to a non-cooperative target (intruder) at the moment its track confirms
                        self.stats["confirm_ranges_nc"].append(
                            float(np.hypot(*(fleet.pos[j, :2] - fleet.pos[i, :2]))))
            else:
                tr[j]["misses"] += 1
                if tr[j]["misses"] > p.coast_frames:
                    del tr[j]
                    self.stats["tracks_dropped"] += 1

    def _deliver(self, t: float):
        for i in range(self.n):
            due = [item for item in self.pending[i] if item[0] <= t]
            self.pending[i] = [item for item in self.pending[i] if item[0] > t]
            for _, j, pos, meas_t in due:
                tr = self.tracks[i].get(j)
                if tr is None or meas_t < tr["meas_t"]:   # dropped already, or out-of-order
                    continue
                if tr["pos"] is not None:
                    v_inst = (pos - tr["pos"]) / max(meas_t - tr["meas_t"], 1e-6)
                    tr["vel"] += self.p.vel_smooth * (v_inst - tr["vel"])
                tr["pos"] = pos
                tr["meas_t"] = meas_t
                self.stats["deliveries"] += 1

    # ------------------------------------------------------------------ what the policy sees
    def neighbours(self, i: int) -> list[tuple[int, np.ndarray, np.ndarray]]:
        """Confirmed tracks of vehicle i: (target index, perceived position, perceived velocity)."""
        if i >= self.n:
            return []
        return [(j, tr["pos"], tr["vel"]) for j, tr in self.tracks[i].items()
                if tr["confirmed"] and tr["pos"] is not None]

    def detection_probability(self, range_m: float) -> float:
        """Per-frame detection probability at `range_m` (the recall-bin model, FOV assumed)."""
        area = (self.f_px * self.p.target_size_m / max(range_m, 1e-6)) ** 2
        return float(self.recall[min(int(np.searchsorted(AREA_BINS, area)), len(self.recall) - 1)])

    def stats_dict(self) -> dict:
        lists = ("first_detection_ranges", "confirm_ranges_nc")
        return {k: (len(v) if k in lists else int(v)) for k, v in self.stats.items()} | {
            "first_detection_ranges_m": [round(float(r), 1) for r in self.stats["first_detection_ranges"]],
            "confirm_ranges_nc_m": [round(float(r), 1) for r in self.stats["confirm_ranges_nc"]],
            "frame_period_s": round(self.period, 4), "f_px": round(self.f_px, 1)}

    def info(self) -> dict:
        return {"params": asdict(self.p), "stats": self.stats_dict()}
