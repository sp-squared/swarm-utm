"""Raw model outputs -> detections. Pure numpy (no cv2/torch) so it is unit-testable anywhere.

Every decoder returns an (N, 6) float32 array: x1, y1, x2, y2, score, class id in original-image
coordinates. Class ids pass through the zero-shot map (COCO class name -> "drone"); predictions of
unmapped classes are dropped and mapped ones all become class 0 (detectbench.models.DRONE).

Three output styles cover the benchmark:
* decode_yolo_raw      - YOLO26 raw head (1, 4+C, A) or (1, A, 4+C): needs conf filter + NMS.
                         Used for INT8 engines on JetPack 6, where the NMS-free head cannot be built
                         (ultralytics issue #23841), and for nms=None exports.
* decode_yolo_end2end  - YOLO26 NMS-free head (1, N, 6): final boxes, conf filter only.
* decode_detr          - RF-DETR (dets (1,Q,4) normalized cxcywh + labels (1,Q,C)): set prediction,
                         no NMS by construction.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .models import COCO_91_CLASSES, COCO_CLASSES, DRONE


@dataclass(frozen=True)
class PreMeta:
    """Geometry of one preprocessed frame: how model-input coords map back to the original image."""
    orig_w: int
    orig_h: int
    in_w: int
    in_h: int
    scale_x: float
    scale_y: float
    pad_x: float = 0.0
    pad_y: float = 0.0

    def map_back(self, boxes: np.ndarray) -> np.ndarray:
        """(N,4) xyxy in model-input coords -> original-image coords, clipped to the frame."""
        b = np.asarray(boxes, dtype=np.float64).reshape(-1, 4).copy()
        b[:, [0, 2]] = (b[:, [0, 2]] - self.pad_x) / self.scale_x
        b[:, [1, 3]] = (b[:, [1, 3]] - self.pad_y) / self.scale_y
        b[:, [0, 2]] = np.clip(b[:, [0, 2]], 0, self.orig_w)
        b[:, [1, 3]] = np.clip(b[:, [1, 3]], 0, self.orig_h)
        return b


def nms(boxes: np.ndarray, scores: np.ndarray, iou_thr: float) -> list[int]:
    """Standard greedy NMS. Returns kept indices, score order."""
    boxes = np.asarray(boxes, dtype=np.float64).reshape(-1, 4)
    scores = np.asarray(scores, dtype=np.float64).reshape(-1)
    if len(boxes) == 0:
        return []
    x1, y1, x2, y2 = boxes.T
    areas = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    order = np.argsort(-scores)
    keep = []
    suppressed = np.zeros(len(boxes), dtype=bool)
    for i in order:
        if suppressed[i]:
            continue
        keep.append(int(i))
        xx1 = np.maximum(x1[i], x1)
        yy1 = np.maximum(y1[i], y1)
        xx2 = np.minimum(x2[i], x2)
        yy2 = np.minimum(y2[i], y2)
        inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
        iou = inter / np.maximum(areas[i] + areas - inter, 1e-12)
        suppressed |= iou > iou_thr  # i suppresses itself (IoU 1.0); it is already in keep
    return keep


def _cxcywh_to_xyxy(b: np.ndarray) -> np.ndarray:
    out = np.empty_like(b)
    out[:, 0] = b[:, 0] - b[:, 2] / 2
    out[:, 1] = b[:, 1] - b[:, 3] / 2
    out[:, 2] = b[:, 0] + b[:, 2] / 2
    out[:, 3] = b[:, 1] + b[:, 3] / 2
    return out


def _maybe_sigmoid(x: np.ndarray) -> np.ndarray:
    if x.size and (x.min() < 0.0 or x.max() > 1.0):
        return 1.0 / (1.0 + np.exp(-x))
    return x


def _finish(xyxy_in: np.ndarray, conf: np.ndarray, cls_id: np.ndarray, meta: PreMeta,
            conf_thr: float, class_names: list[str], keep_names: set[str]) -> np.ndarray:
    """Score filter, zero-shot class map, coordinate map-back -> (N,6)."""
    sel = conf >= conf_thr
    xyxy_in, conf, cls_id = xyxy_in[sel], conf[sel], cls_id[sel]
    if len(conf) == 0:
        return np.zeros((0, 6), dtype=np.float32)
    names = np.array([class_names[c] if 0 <= c < len(class_names) else "" for c in cls_id])
    sel = np.array([n in keep_names for n in names])
    if not sel.any():
        return np.zeros((0, 6), dtype=np.float32)
    xyxy = meta.map_back(xyxy_in[sel])
    out = np.concatenate([xyxy, conf[sel, None],
                          np.full((int(sel.sum()), 1), float(DRONE))], axis=1)
    return out.astype(np.float32)


def decode_yolo_raw(raw: np.ndarray, meta: PreMeta, conf_thr: float, nms_iou: float,
                    class_names: list[str] | None = None,
                    keep_names: set[str] | frozenset = frozenset()) -> np.ndarray:
    class_names = class_names or COCO_CLASSES
    arr = np.asarray(raw, dtype=np.float64)
    arr = arr[0] if arr.ndim == 3 else arr
    nc = len(class_names)
    if arr.shape[0] == 4 + nc and arr.shape[1] != 4 + nc:
        arr = arr.T                      # (4+C, A) -> (A, 4+C)
    boxes_in = _cxcywh_to_xyxy(arr[:, :4])
    cls_scores = arr[:, 4:4 + nc]
    cls_id = cls_scores.argmax(axis=1)
    conf = cls_scores[np.arange(len(cls_id)), cls_id]
    # zero-shot: drop unmapped classes first, so NMS runs in the single-class drone space
    keep_mask = np.array([class_names[c] in keep_names if 0 <= c < len(class_names) else False
                          for c in cls_id])
    sel = (conf >= conf_thr) & keep_mask
    boxes_in, conf, cls_id = boxes_in[sel], conf[sel], cls_id[sel]
    keep = nms(boxes_in, conf, nms_iou)
    return _finish(boxes_in[keep], conf[keep], cls_id[keep], meta, 0.0, class_names,
                   set(keep_names))


def decode_yolo_end2end(raw: np.ndarray, meta: PreMeta, conf_thr: float,
                        class_names: list[str] | None = None,
                        keep_names: set[str] | frozenset = frozenset()) -> np.ndarray:
    class_names = class_names or COCO_CLASSES
    arr = np.asarray(raw, dtype=np.float64).reshape(-1, 6)
    return _finish(arr[:, :4], arr[:, 4], arr[:, 5].astype(int), meta, conf_thr,
                   class_names, set(keep_names))


def decode_detr(outputs, meta: PreMeta, conf_thr: float,
                class_names: list[str] | None = None,
                keep_names: set[str] | frozenset = frozenset()) -> np.ndarray:
    """RF-DETR raw outputs: dict (or name->array mapping) with box and logit tensors.

    Boxes are normalized cxcywh; labels are per-query class logits (sigmoid, not softmax: DETR).
    RF-DETR's label space is the sparse COCO 91-id space (airplane=5, bird=16, kite=38).
    """
    class_names = class_names or COCO_91_CLASSES
    if isinstance(outputs, dict):
        get = lambda *keys: next((outputs[k] for k in keys if k in outputs), None)  # noqa: E731
        boxes = get("dets", "pred_boxes", "boxes")
        logits = get("labels", "pred_logits", "logits")
    else:                                # tuple/list of arrays: box tensor first, logits second
        arrs = [np.asarray(o) for o in outputs]
        boxes = next(a for a in arrs if a.shape[-1] == 4)
        logits = next(a for a in arrs if a.shape[-1] != 4)
    boxes = np.asarray(boxes, dtype=np.float64).reshape(-1, 4)
    probs = _maybe_sigmoid(np.asarray(logits, dtype=np.float64)).reshape(len(boxes), -1)
    cls_id = probs.argmax(axis=1)
    conf = probs[np.arange(len(cls_id)), cls_id]
    xyxy_norm = _cxcywh_to_xyxy(np.clip(boxes, 0.0, 1.0))
    xyxy_in = xyxy_norm * np.array([meta.in_w, meta.in_h, meta.in_w, meta.in_h])
    return _finish(xyxy_in, conf, cls_id, meta, conf_thr, class_names, set(keep_names))
