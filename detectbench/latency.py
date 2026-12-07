"""Latency runs: warmup, then N measured frames through the full path; p50/p95/p99 per stage and
end to end, plus deadline-miss counts at the configured budgets (a safety loop cares about the
slow frames, not the mean)."""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np

from .config import BenchConfig
from .metrics import percentiles
from .monitor import Monitor
from .pipeline import run_pipeline
from .runner import default_source, prepare, run_dir, write_json
from .track import ByteTracker

STAGES = ("pre_ms", "inf_ms", "dec_ms", "trk_ms", "total_ms")


def summarize_timings(timings, budgets_ms) -> dict:
    out = {"frames": len(timings)}
    for stage in STAGES:
        vals = [getattr(t, stage) for t in timings]
        out[stage] = percentiles(vals) | {"max": float(np.max(vals)) if vals else float("nan"),
                                          "mean": float(np.mean(vals)) if vals else float("nan")}
    totals = [t.total_ms for t in timings]
    out["deadline_misses"] = {f"{b:g}ms": int(sum(1 for v in totals if v > b))
                              for b in budgets_ms}
    out["fps_mean"] = 1000.0 / float(np.mean(totals)) if totals else float("nan")
    return out


def run_latency(cfg: BenchConfig, model: str, precision: str,
                source_path: Path | None = None, frames: int | None = None,
                warmup: int | None = None, runtime: str = "auto") -> dict:
    backend, pre_fn, decode_fn, source, imgsz = prepare(
        cfg, model, precision, source_path or default_source(cfg), runtime)
    out = run_dir(cfg, model, precision, "latency")
    monitor = Monitor(cfg.monitor_hz, cfg.monitor_backend, out / "monitor.jsonl")
    tracker = ByteTracker(cfg.score_threshold, int(cfg.sustained_fps))
    monitor.start()
    t0 = time.time()
    try:
        run_pipeline(backend, pre_fn, decode_fn, source, warmup if warmup is not None
                     else cfg.latency_warmup, tracker=tracker)
        timings = run_pipeline(backend, pre_fn, decode_fn, source,
                               frames or cfg.latency_frames, tracker=tracker)
    finally:
        mem = monitor.stop()
        backend.close()
    with (out / "frames.jsonl").open("w") as f:
        for t in timings:
            f.write(json.dumps(t.as_dict()) + "\n")
    result = {
        "kind": "latency", "model": model, "precision": precision, "imgsz": imgsz,
        "wall_s": round(time.time() - t0, 1),
        "backend": backend.describe(),
        "stats": summarize_timings(timings, cfg.budgets_ms),
        "memory": mem,
        "notes": ["pytorch rows fold pre/post-processing into the model call "
                  "(pre/decode read 0)"] if backend.integrated else [],
    }
    write_json(out / "latency.json", result)
    return result
