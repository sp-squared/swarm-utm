"""Model registry: artifact locations, COCO class table, engine file naming."""
from __future__ import annotations

from pathlib import Path

from .config import ModelSpec

# COCO's 80 classes in the order the pretrained checkpoints use (index = class id).
COCO_CLASSES = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog",
    "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella",
    "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite",
    "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle",
    "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich",
    "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote",
    "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book",
    "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]

DRONE = 0  # class id in the benchmark's output space (after the zero-shot mapping)


def artifact_path(out_root: Path, spec: ModelSpec, precision: str,
                  runtime: str = "trt") -> Path:
    """Where detect_export.py writes the built artifact for one config."""
    if runtime == "onnx":
        return out_root / "engines" / f"{spec.name}_{precision}.onnx"
    suffix = ".engine" if spec.family == "yolo" else ".trt"
    return out_root / "engines" / f"{spec.name}_{precision}{suffix}"


def onnx_path(out_root: Path, spec: ModelSpec) -> Path:
    return out_root / "engines" / f"{spec.name}.onnx"
