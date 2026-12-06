"""Frame -> model input blob, per family. cv2 is imported lazily so the module loads without it.

YOLO: letterbox to a square (keep aspect, pad 114), BGR->RGB, /255.
RF-DETR: plain resize to its square resolution, BGR->RGB, /255, ImageNet mean/std (DETR convention).
Both return (blob (1,3,H,W) float32, PreMeta) with PreMeta carrying the geometry to map boxes back.
"""
from __future__ import annotations

import numpy as np

from .decode import PreMeta

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def letterbox(img: np.ndarray, size: int, fill: int = 114):
    """Resize keeping aspect so the long side is `size`, pad to (size, size). -> (img, scale, px, py)"""
    import cv2
    h, w = img.shape[:2]
    scale = size / max(h, w)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    out = np.full((size, size, 3), fill, dtype=np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    out[py:py + nh, px:px + nw] = resized
    return out, scale, px, py


def _to_blob(img_rgb: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(img_rgb.transpose(2, 0, 1)[None], dtype=np.float32)


def yolo_preprocess(frame_bgr: np.ndarray, imgsz: int):
    import cv2
    boxed, scale, px, py = letterbox(frame_bgr, imgsz)
    rgb = cv2.cvtColor(boxed, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    h, w = frame_bgr.shape[:2]
    meta = PreMeta(orig_w=w, orig_h=h, in_w=imgsz, in_h=imgsz,
                   scale_x=scale, scale_y=scale, pad_x=px, pad_y=py)
    return _to_blob(rgb), meta


def rfdetr_preprocess(frame_bgr: np.ndarray, res: int):
    import cv2
    h, w = frame_bgr.shape[:2]
    resized = cv2.resize(frame_bgr, (res, res), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    rgb = (rgb - IMAGENET_MEAN) / IMAGENET_STD
    meta = PreMeta(orig_w=w, orig_h=h, in_w=res, in_h=res,
                   scale_x=res / w, scale_y=res / h)
    return _to_blob(rgb), meta


PREPROCESS = {"yolo": yolo_preprocess, "rfdetr": rfdetr_preprocess}
