#!/usr/bin/env bash
# Full benchmark matrix: export every artifact, then latency + accuracy + sustained per config.
#
#   bash scripts/detect_matrix.sh                     # TensorRT (Jetson)
#   bash scripts/detect_matrix.sh --runtime onnx      # dev machine / no TensorRT
#   bash scripts/detect_matrix.sh --runtime onnx --quick   # short versions of each run
#
# Windows: run from Git Bash, not PowerShell's `bash` (that is WSL — its python3 does not see the
# .venv-detect venv and fails with ModuleNotFoundError).
set -euo pipefail
cd "$(dirname "$0")/.."
RUNTIME=trt
QUICK=0
while [ $# -gt 0 ]; do
  case "$1" in
    --runtime) RUNTIME="$2"; shift 2 ;;
    --quick) QUICK=1; shift ;;
    *) echo "unknown arg: $1" >&2; exit 2 ;;
  esac
done
PY=python3
if [ -x .venv-detect/Scripts/python ]; then PY=.venv-detect/Scripts/python; fi
if [ -x .venv-detect/bin/python ]; then PY=.venv-detect/bin/python; fi

LAT_ARGS=(); ACC_ARGS=(); SUS_ARGS=()
if [ "$QUICK" = 1 ]; then
  LAT_ARGS=(--frames 300 --warmup 30); ACC_ARGS=(--limit 200); SUS_ARGS=(--duration 120)
fi

$PY scripts/detect_export.py --runtime "$RUNTIME"
for m in yolo26n yolo26s rfdetr_nano; do
  for p in fp32 int8; do
    echo "=== $m $p ==="
    $PY scripts/detect_latency.py  --model "$m" --precision "$p" --runtime auto "${LAT_ARGS[@]}"
    $PY scripts/detect_accuracy.py --model "$m" --precision "$p" --runtime auto "${ACC_ARGS[@]}"
    $PY scripts/detect_sustained.py --model "$m" --precision "$p" --runtime auto "${SUS_ARGS[@]}"
  done
done
$PY scripts/detect_report.py
