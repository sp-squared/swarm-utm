#!/usr/bin/env bash
# Smoke test for the detection benchmark: one config end to end on the Jetson.
# Export YOLO26n FP32, 100-frame latency run, 50-image accuracy run, report.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 scripts/detect_export.py --model yolo26n --precision fp32
python3 scripts/detect_latency.py --model yolo26n --precision fp32 --frames 100 --warmup 20
python3 scripts/detect_accuracy.py --model yolo26n --precision fp32 --limit 50
python3 scripts/detect_report.py
