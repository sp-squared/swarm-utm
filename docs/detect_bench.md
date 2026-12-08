# Detection benchmark (detectbench/)

The simulation's default neighbour model is perfect broadcast (Remote ID / ADS-B-like); the camera
alternative (`swarm_sim/sensing.py`, `--sensing vision`) is parameterised by the numbers below. A
real detect-and-avoid loop needs a vision detector, and choosing one needs honest numbers. This
benchmark measures **YOLO26n, YOLO26s and RF-DETR Nano**, each at **FP32 and INT8**, on a
**Jetson Orin Nano** — the class of device a drone-detection safety loop would actually run on.

What it reports (per model × precision):

* **Latency**: p50 / p95 / p99 / max, end to end *and* per stage (resize, normalize, inference,
  decode, tracker update), plus deadline-miss counts at 33.3 ms and 66.7 ms. A single slow frame is
  what hurts a safety loop, so the mean is deliberately not the headline.
* **Accuracy**: mAP@50 and recall binned by target size (pixel area, the distance proxy), computed
  from the exact artifact being benchmarked.
* **Quantization cost**: FP32 → INT8 mAP@50 delta per model.
* **Sustained behavior**: 10 minutes paced at 30 FPS; first-minute vs last-minute latency and
  tegrastats logs catch thermal throttling.
* **Memory**: peak process RSS and peak system RAM.

## Hardware and software

* Target: Jetson Orin Nano, JetPack 6.x (L4T r36, TensorRT 10). The harness runs **on the Jetson**;
  the Windows workstation is for editing and unit tests only. TensorRT engines are built for one GPU
  and one TensorRT version — always export on the Jetson, never copy engines from elsewhere.
* TensorRT comes from JetPack (never pip-install it on L4T). Torch comes from the jetson-ai-lab
  wheel index (the Dockerfile handles both). `scripts/jetson_preflight.sh` prints the L4T version,
  TensorRT, torch, disk, docker runtimes and a tegrastats sample before you start.

## Setup

```bash
# from the workstation: push the repo and run the preflight
JETSON_HOST=jetson.local bash scripts/jetson_push.sh -- bash scripts/jetson_preflight.sh

# on the Jetson, either Docker:
docker compose -f docker/compose.yaml --profile jetson build detect
docker compose -f docker/compose.yaml --profile jetson run --rm detect bash scripts/detect_demo.sh

# or a native venv (JetPack's python3):
pip3 install --extra-index-url https://pypi.jetson-ai-lab.dev/jp6/cu126 torch torchvision
pip3 install -r requirements-detect.txt
bash scripts/detect_demo.sh
```

`detect_demo.sh` is the smoke test: export YOLO26n FP32, 100-frame latency run, 50-image accuracy
run, report.

## Running without a Jetson (dev / simulation mode)

The harness is backend-pluggable, so the whole matrix also runs on a workstation with **ONNX
Runtime** instead of TensorRT: `--runtime onnx` on every script (or leave `--runtime auto`, which
picks TensorRT when an engine exists and ONNX otherwise). FP32 uses the framework's ONNX export;
INT8 uses static QDQ quantization (entropy calibration, same 512-image subset) via
`onnxruntime.quantization` — no TensorRT needed. A CUDA build of torch/onnxruntime is used when
available, else CPU.

```bash
python -m venv .venv-detect && .venv-detect/Scripts/pip install torch torchvision \
  --index-url https://download.pytorch.org/whl/cu126   # or the cpu index on a GPU-less machine
.venv-detect/Scripts/pip install -r requirements-detect.txt
.venv-detect/Scripts/python scripts/detect_export.py --runtime onnx
# then the same detect_* commands with --runtime auto
```

Dev-machine numbers are for **relative comparison only** (model vs model, FP32 vs INT8); they are
not Jetson latency. The report's backend column says which runtime produced each row.

Practical notes from bringing up the ONNX path (all handled in code, listed for the record):

* `supervision` is pinned `<0.31` — ByteTrack was removed from supervision in 0.31; 0.30.x is the
  last line that has it and still satisfies rfdetr.
* torch/torchvision must be a matched pair from the same index (e.g. 2.10.0+cu126 / 0.25.0+cu126).
  A plain `pip install -r requirements-detect.txt` after the torch install can silently replace a
  CUDA torch with a CPU build — reinstall the pair with `--force-reinstall --no-deps` if that
  happens. torchvision 0.29.x excludes Python 3.14.1, hence the 2.10 pair on this machine.
* ONNX INT8 uses **MinMax** calibration on 128 images (`calibration.onnx_images`): onnxruntime's
  Entropy calibrator buffers intermediate tensors for every calibration image (tens of GB at
  640 px), and MinMax matches TensorRT's own GPU default. The detection **head is excluded from
  quantization** (`_head_nodes`): box coordinates and class scores share one output tensor, and a
  per-tensor INT8 scale tuned to the coordinates crushes the scores to zero — without the
  exclusion, INT8 mAP collapses to 0. TensorRT does the equivalent per-layer fallback itself.
* Sustained runs are **time-bounded**, not frame-bounded: on hardware slower than the 30 FPS
  cadence the run still lasts exactly `duration_s` of wall time.

## Full matrix

```bash
python3 scripts/detect_export.py                     # 6 engines (3 models x FP32/INT8), ~30-60 min
for m in yolo26n yolo26s rfdetr_nano; do
  for p in fp32 int8; do
    python3 scripts/detect_latency.py  --model $m --precision $p
    python3 scripts/detect_accuracy.py --model $m --precision $p
    python3 scripts/detect_sustained.py --model $m --precision $p   # 10 min each
  done
done
python3 scripts/detect_report.py                     # writes docs/results/detect.md
```

Add `--precision torch` to any run for the PyTorch reference row (same pipeline, eager model).

## Methodology

* **Pipeline**: frame → resize/letterbox → normalize → inference → decode → ByteTrack update
  (supervision, identical parameters for every model). Each stage is wall-clock timed per frame;
  TensorRT execution is synchronized before the inference stage ends, so stage times include the
  GPU. PyTorch reference rows fold pre/post-processing into `predict()`; their decode column reads
  0 and the report marks them *(in-model)*.
* **Latency protocol**: ≥100 warmup frames discarded (engine warmup, allocator, clocks), then 3000
  measured frames, batch 1, full speed. Percentiles are nearest-rank. The frame source is the
  dataset's eval images, looped.
* **Sustained protocol**: 600 s paced at 30 FPS (the deployment cadence — a camera does not deliver
  frames faster). First and last 60 s windows are compared; the monitor logs tegrastats at 1 Hz
  (RAM, GR3D, temps, power) plus process RSS. `sustained.png` plots latency and temperature vs time.
* **Memory on a Jetson**: unified memory — the GPU allocates from system RAM and there is no NVML.
  "Peak sys RAM" is the honest GPU+CPU footprint; "peak RSS" is the benchmark process alone. The
  report says this rather than inventing a GPU-memory number.
* **Input resolution**: each model at its native default (YOLO26: 640; RF-DETR Nano: from its
  config, recorded in the engine sidecar). Cross-model resolution matching is a follow-up, not part
  of these numbers.
* **INT8**: post-training quantization with entropy calibration on a fixed seeded subset of 512
  train-split images (the same set for every model). YOLO26 INT8 exports with `nms=False`: the
  NMS-free head cannot be built in INT8 on JetPack 6's TensorRT 10.3 (ultralytics issue #23841), so
  the export falls back to raw predictions and the harness decodes + NMSes them itself — the decode
  stage makes that cost visible.

## Accuracy: dataset and the zero-shot caveat

Default dataset: [`pathikg/drone-detection-dataset`](https://huggingface.co/datasets/pathikg/drone-detection-dataset)
(Hugging Face, COCO boxes, MIT license, downloaded automatically, no account). Fallback: a manual
COCO-formatted drop-in at `data/detect/drone-detection-hf/` (e.g. converted DUT-Anti-UAV); the
loader uses it as-is when present.

**The models are COCO-pretrained and have no "drone" class.** Accuracy is zero-shot: predictions of
the COCO classes `airplane`, `bird` and `kite` count as drone (config `zero_shot_map`), everything
else is dropped. Zero-shot numbers answer "what do you get out of the box"; they are not a ceiling.
Fine-tuned checkpoints can be benchmarked unchanged via `weights:` in the config — that is the
planned follow-up, and the tables will then lose the zero-shot label.

* **mAP@50**: single class, IoU 0.50, 101-point interpolation, COCO conventions. Computed from the
  benchmarked artifact (the INT8 engine for INT8 rows), decoded with a 0.01 score floor.
* **Recall by size**: ground-truth boxes binned by pixel area (`<16², 16–32², 32–64², 64–128²,
  ≥128²` px — small distant drones land in the left bins), recall at the operating threshold (0.25)
  and IoU 0.50. A model that finds drones at 20 m but not 60 m shows up here, not in the headline
  mAP.

## Layout

```
detectbench/   config, models, backends (TensorRT / ONNX / PyTorch), decode, preprocess, pipeline,
               track, latency, sustained, accuracy, dataset, monitor, report
scripts/       detect_export.py, detect_latency.py, detect_sustained.py, detect_accuracy.py,
               detect_report.py, detect_demo.sh, jetson_push.sh, jetson_preflight.sh
configs/       detect_bench.yaml
docker/        detect-jetson.Dockerfile + the `detect` compose service (profile: jetson)
runs_detect/   engines, calib, per-run latency/accuracy/sustained output (not tracked)
tests/         test_detect_bench.py (metric math, decoders, monitor parsing, report sanity)
```
