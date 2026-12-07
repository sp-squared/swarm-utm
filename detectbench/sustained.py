"""Sustained runs: 10 minutes paced at the deployment cadence (default 30 FPS), tegrastats logging
throughout. Compares the first and last windows to catch thermal throttling, and plots latency and
GPU temperature against time."""
from __future__ import annotations

import json
import time
from pathlib import Path

from .config import BenchConfig
from .latency import summarize_timings
from .metrics import percentiles
from .monitor import Monitor
from .pipeline import run_pipeline
from .runner import default_source, prepare, run_dir, write_json
from .track import ByteTracker


def _window(timings, t_lo: float, t_hi: float):
    return [t for t in timings if t_lo <= t.t_s < t_hi]


def run_sustained(cfg: BenchConfig, model: str, precision: str,
                  source_path: Path | None = None, duration_s: float | None = None,
                  runtime: str = "auto") -> dict:
    backend, pre_fn, decode_fn, source, imgsz = prepare(
        cfg, model, precision, source_path or default_source(cfg), runtime)
    out = run_dir(cfg, model, precision, "sustained")
    duration = duration_s or cfg.sustained_duration_s
    # time-bounded: on hardware slower than the cadence the run still lasts `duration` seconds
    n_frames = int(duration * cfg.sustained_fps * 4)  # upper bound only
    monitor = Monitor(cfg.monitor_hz, cfg.monitor_backend, out / "monitor.jsonl")
    tracker = ByteTracker(cfg.score_threshold, int(cfg.sustained_fps))
    monitor.start()
    t0 = time.time()
    try:
        run_pipeline(backend, pre_fn, decode_fn, source, 30, tracker=tracker)  # warm the clocks
        timings = run_pipeline(backend, pre_fn, decode_fn, source, n_frames,
                               tracker=tracker, pace_fps=cfg.sustained_fps,
                               max_duration_s=duration)
    finally:
        mem = monitor.stop()
        backend.close()
    w = cfg.sustained_window_s
    first, last = _window(timings, 0, w), _window(timings, duration - w, duration + 1)
    first_stats = summarize_timings(first, cfg.budgets_ms)
    last_stats = summarize_timings(last, cfg.budgets_ms)
    with (out / "frames.jsonl").open("w") as f:
        for t in timings:
            f.write(json.dumps(t.as_dict()) + "\n")
    _plot(timings, monitor.records, out / "sustained.png")
    result = {
        "kind": "sustained", "model": model, "precision": precision, "imgsz": imgsz,
        "duration_s": duration, "fps_paced": cfg.sustained_fps, "window_s": w,
        "wall_s": round(time.time() - t0, 1),
        "backend": backend.describe(),
        "first_window": first_stats, "last_window": last_stats,
        "throttle_delta_ms": {
            "p50": last_stats["total_ms"]["p50"] - first_stats["total_ms"]["p50"],
            "p95": last_stats["total_ms"]["p95"] - first_stats["total_ms"]["p95"],
            "p99": last_stats["total_ms"]["p99"] - first_stats["total_ms"]["p99"],
        },
        "memory": mem,
        "monitor_samples": len(monitor.records),
    }
    write_json(out / "sustained.json", result)
    return result


def _plot(timings, records, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(10, 6), dpi=150, sharex=True)
    ax.plot([t.t_s for t in timings], [t.total_ms for t in timings], lw=0.4, alpha=0.6)
    ax.set_ylabel("end-to-end latency (ms)")
    ax.grid(alpha=0.3)
    if records:
        t0 = records[0]["t"]
        temps = [(r["t"] - t0, r["gpu_temp_c"]) for r in records if "gpu_temp_c" in r]
        utils = [(r["t"] - t0, r["gpu_util_pct"]) for r in records if "gpu_util_pct" in r]
        if temps:
            ax2.plot(*zip(*temps), color="tab:red", label="GPU temp (C)")
        if utils:
            ax2.plot(*zip(*utils), color="tab:blue", alpha=0.5, label="GPU util (%)")
        ax2.legend()
        ax2.grid(alpha=0.3)
    ax2.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path)
