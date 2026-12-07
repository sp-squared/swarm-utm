"""Accuracy runs: mAP@50 and size-binned recall on the eval split, computed from the exact artifact
being benchmarked (the TensorRT engine for fp32/int8 rows, PyTorch for reference rows).

The models are COCO-pretrained, so this is zero-shot drone detection through the class map in
configs/detect_bench.yaml; every table says so. mAP uses a low score floor (the full PR curve);
the recall bins use the operating threshold from the config.
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from .config import BenchConfig
from .dataset import eval_images
from .metrics import ap50, recall_by_size
from .runner import prepare, run_dir, write_json

MAP_CONF_FLOOR = 0.01  # decode floor for the mAP PR curve (the operating threshold is for recall)


def run_accuracy(cfg: BenchConfig, model: str, precision: str,
                 limit: int | None = None, runtime: str = "auto") -> dict:
    import cv2
    backend, pre_fn, decode_fn, _, imgsz = prepare(cfg, model, precision, runtime=runtime)
    if not backend.integrated:
        # mAP wants the full score curve, so decode with a low floor, not the operating threshold
        from .runner import make_decoder
        decode_fn = make_decoder(cfg, cfg.model(model), backend, conf_thr=MAP_CONF_FLOOR)

        def detect(frame):
            blob, meta = pre_fn(frame)
            return decode_fn(backend.infer(blob), meta)
    else:
        detect = backend.infer_frame

    images = eval_images(cfg)
    if limit:
        images = images[:limit]
    root = cfg.dataset.root / "images"
    gt_per_image, preds_per_image = [], []
    t0 = time.time()
    try:
        for rec in images:
            frame = cv2.imread(str(root / rec["file"]))
            if frame is None:
                continue
            dets = detect(frame)
            gt_per_image.append(rec["boxes"])
            preds_per_image.append(dets[:, :5] if len(dets) else np.zeros((0, 5)))
    finally:
        backend.close()
    out = run_dir(cfg, model, precision, "accuracy")
    result = {
        "kind": "accuracy", "model": model, "precision": precision, "imgsz": imgsz,
        "zero_shot": True, "class_map": cfg.zero_shot_map,
        "n_images": len(gt_per_image),
        "n_gt": int(sum(len(g) for g in gt_per_image)),
        "map50": ap50(gt_per_image, preds_per_image),
        "recall_by_size": recall_by_size(gt_per_image, preds_per_image,
                                         cfg.score_threshold, cfg.recall_bins_px),
        "wall_s": round(time.time() - t0, 1),
        "backend": backend.describe(),
    }
    write_json(out / "accuracy.json", result)
    return result
