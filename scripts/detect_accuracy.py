"""Accuracy run for one config: zero-shot mAP@50 and recall binned by target size on the dataset's
eval split, computed from the exact artifact being benchmarked.

    python scripts/detect_accuracy.py --model yolo26n --precision fp32 [--limit 2000]

Writes runs_detect/<model>_<precision>/accuracy/accuracy.json.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.accuracy import run_accuracy  # noqa: E402
from detectbench.config import load_config  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=ROOT / "configs/detect_bench.yaml")
ap.add_argument("--model", required=True)
ap.add_argument("--precision", required=True, help="fp32 | int8 | torch")
ap.add_argument("--limit", type=int, help="max eval images (default: config)")
ap.add_argument("--runtime", choices=["auto", "trt", "onnx"], default="auto")
args = ap.parse_args()

cfg = load_config(args.config)
r = run_accuracy(cfg, args.model, args.precision, limit=args.limit, runtime=args.runtime)
print(json.dumps({"model": args.model, "precision": args.precision,
                  "zero_shot": r["zero_shot"], "map50": round(r["map50"], 4),
                  "n_images": r["n_images"], "n_gt": r["n_gt"],
                  "recall_by_size": {b["label"]: b["recall"]
                                     for b in r["recall_by_size"]["bins"]}}, indent=1))
print(f"-> {cfg.out_root / (args.model + '_' + args.precision) / 'accuracy'}")
