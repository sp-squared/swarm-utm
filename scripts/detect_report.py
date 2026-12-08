"""Render the comparison tables from every run under runs_detect/ into docs/results/detect.md.

    python scripts/detect_report.py [--out docs/results/detect.md]

Sanity warnings (out-of-order percentiles, INT8 beating FP32 beyond noise, missing monitor logs)
go to stderr.
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.config import load_config  # noqa: E402
from detectbench.report import write_report  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", type=Path, default=ROOT / "configs/detect_bench.yaml")
ap.add_argument("--out", type=Path, default=ROOT / "docs/results/detect.md")
args = ap.parse_args()

cfg = load_config(args.config)
out, warnings = write_report(cfg, args.out)
sys.stdout.reconfigure(encoding="utf-8", errors="replace")  # Windows consoles default to cp1252
print(out.read_text(encoding="utf-8"))
for w in warnings:
    print(f"WARNING: {w}", file=sys.stderr)
print(f"-> {out}")
