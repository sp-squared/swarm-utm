"""Export TensorRT engines for the detection benchmark (run on the Jetson).

    python scripts/detect_export.py [--model yolo26n] [--precision fp32]

Without filters, exports every model x precision in configs/detect_bench.yaml. INT8 calibrates on
a fixed seeded subset of the dataset's train split (runs_detect/calib/). Engines land in
runs_detect/engines/ with a .json sidecar (input size, calibration, date).
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.backends import export_model  # noqa: E402
from detectbench.config import load_config  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=ROOT / "configs/detect_bench.yaml")
ap.add_argument("--model", help="one model from the config (default: all)")
ap.add_argument("--precision", choices=["fp32", "int8"], help="one precision (default: all)")
ap.add_argument("--runtime", choices=["trt", "onnx"], default="trt",
                help="trt on the Jetson (default); onnx where TensorRT is unavailable")
args = ap.parse_args()

cfg = load_config(args.config)
models = [args.model] if args.model else list(cfg.models)
precisions = [args.precision] if args.precision else list(cfg.precisions)
for m in models:
    for p in precisions:
        out = export_model(cfg, cfg.model(m), p, runtime=args.runtime)
        print(json.dumps({"model": m, "precision": p, "runtime": args.runtime,
                          "artifact": str(out), "mb": round(out.stat().st_size / 1e6, 1)}))
print(f"-> {cfg.out_root / 'engines'}")
