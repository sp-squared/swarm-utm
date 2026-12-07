"""Latency run for one config: warmup, then N frames through resize -> normalize -> inference ->
decode -> tracker, reporting p50/p95/p99/max per stage and end to end.

    python scripts/detect_latency.py --model yolo26n --precision fp32 [--frames 3000] [--source PATH]

Writes runs_detect/<model>_<precision>/latency/{latency.json, frames.jsonl, monitor.jsonl}.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.config import load_config  # noqa: E402
from detectbench.latency import run_latency  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=ROOT / "configs/detect_bench.yaml")
ap.add_argument("--model", required=True)
ap.add_argument("--precision", required=True, help="fp32 | int8 | torch")
ap.add_argument("--source", type=Path, help="frame source (default: the dataset's eval images)")
ap.add_argument("--frames", type=int, help="measured frames (default: config)")
ap.add_argument("--warmup", type=int, help="warmup frames (default: config)")
ap.add_argument("--runtime", choices=["auto", "trt", "onnx"], default="auto")
args = ap.parse_args()

cfg = load_config(args.config)
r = run_latency(cfg, args.model, args.precision, source_path=args.source,
                frames=args.frames, warmup=args.warmup, runtime=args.runtime)
s = r["stats"]
print(json.dumps({"model": args.model, "precision": args.precision,
                  "p50_ms": s["total_ms"]["p50"], "p95_ms": s["total_ms"]["p95"],
                  "p99_ms": s["total_ms"]["p99"], "max_ms": s["total_ms"]["max"],
                  "fps_mean": round(s["fps_mean"], 1),
                  "deadline_misses": s["deadline_misses"],
                  "rss_peak_mb": r["memory"]["rss_peak_mb"]}, indent=1))
print(f"-> {cfg.out_root / (args.model + '_' + args.precision) / 'latency'}")
