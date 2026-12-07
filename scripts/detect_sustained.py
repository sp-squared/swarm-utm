"""Sustained run for one config: 10 minutes paced at the deployment cadence, to catch thermal
throttling. Compares the first and last minute and logs tegrastats throughout.

    python scripts/detect_sustained.py --model yolo26n --precision fp32 [--duration 600]

Writes runs_detect/<model>_<precision>/sustained/{sustained.json, frames.jsonl, monitor.jsonl,
sustained.png}.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.config import load_config  # noqa: E402
from detectbench.sustained import run_sustained  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=ROOT / "configs/detect_bench.yaml")
ap.add_argument("--model", required=True)
ap.add_argument("--precision", required=True, help="fp32 | int8 | torch")
ap.add_argument("--source", type=Path, help="frame source (default: the dataset's eval images)")
ap.add_argument("--duration", type=float, help="seconds (default: config, 600)")
ap.add_argument("--runtime", choices=["auto", "trt", "onnx"], default="auto")
args = ap.parse_args()

cfg = load_config(args.config)
r = run_sustained(cfg, args.model, args.precision, source_path=args.source,
                  duration_s=args.duration, runtime=args.runtime)
f, l = r["first_window"]["total_ms"], r["last_window"]["total_ms"]
print(json.dumps({"model": args.model, "precision": args.precision,
                  "first_min_p50_p95": [f["p50"], f["p95"]],
                  "last_min_p50_p95": [l["p50"], l["p95"]],
                  "throttle_delta_ms": r["throttle_delta_ms"],
                  "memory": r["memory"]}, indent=1))
print(f"-> {cfg.out_root / (args.model + '_' + args.precision) / 'sustained'}")
