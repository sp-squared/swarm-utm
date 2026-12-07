"""Shared glue for the run scripts: backend + preprocess + decoder + frame source + output dir."""
from __future__ import annotations

import json
from pathlib import Path

from .backends import Backend, load_backend, native_imgsz
from .config import BenchConfig
from .decode import decode_detr, decode_yolo_end2end, decode_yolo_raw
from .pipeline import make_source
from .preprocess import PREPROCESS


def run_dir(cfg: BenchConfig, model: str, precision: str, kind: str) -> Path:
    d = cfg.out_root / f"{model}_{precision}" / kind
    d.mkdir(parents=True, exist_ok=True)
    return d


def make_pre_fn(cfg: BenchConfig, spec, backend: Backend):
    """Preprocess at the engine's input size when there is an engine (it is authoritative)."""
    imgsz = spec.imgsz
    shapes = backend.describe().get("input_shape") if hasattr(backend, "describe") else None
    if shapes and len(shapes) == 4 and shapes[-1] > 0:
        imgsz = int(shapes[-1])
    imgsz = int(imgsz or native_imgsz(spec))
    fn = PREPROCESS[spec.family]
    return lambda frame: fn(frame, imgsz), imgsz


def make_decoder(cfg: BenchConfig, spec, backend: Backend, conf_thr: float | None = None):
    """Pick the decoder from the family and the engine's output shapes."""
    if backend.integrated:
        return None
    thr = cfg.score_threshold if conf_thr is None else conf_thr
    keep = set(cfg.zero_shot_map)
    if spec.family == "rfdetr":
        return lambda raw, meta: decode_detr(raw, meta, thr, keep_names=keep)
    shapes = backend.describe().get("output_shapes", {})
    end2end = any(s and s[-1] == 6 for s in shapes.values())
    if end2end:  # NMS-free head: final boxes already
        return lambda raw, meta: decode_yolo_end2end(next(iter(raw.values())), meta,
                                                     thr, keep_names=keep)
    return lambda raw, meta: decode_yolo_raw(next(iter(raw.values())), meta,
                                             thr, cfg.nms_iou, keep_names=keep)


def prepare(cfg: BenchConfig, model: str, precision: str, source_path: Path | None = None,
            runtime: str = "auto"):
    """-> (backend, pre_fn, decode_fn, source, imgsz). source is None when no frames are needed."""
    spec = cfg.model(model)
    backend = load_backend(cfg, spec, precision, runtime)
    pre_fn, imgsz = make_pre_fn(cfg, spec, backend)
    decode_fn = make_decoder(cfg, spec, backend)
    source = make_source(source_path) if source_path else None
    return backend, pre_fn, decode_fn, source, imgsz


def default_source(cfg: BenchConfig) -> Path:
    """The latency/sustained frame source: the dataset's eval images (looped)."""
    from .dataset import ensure_dataset
    root = ensure_dataset(cfg)
    return root / "images" / cfg.dataset.eval_split


def write_json(path: Path, obj: dict) -> None:
    path.write_text(json.dumps(obj, indent=1))
