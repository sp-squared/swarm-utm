"""Latency statistics and detection accuracy math. Pure numpy, no cv2/torch: unit-testable anywhere.

mAP@50 follows COCO conventions at a single IoU threshold (0.50): predictions sorted by score,
each matched to the highest-IoU unmatched ground-truth box of the same image, precision interpolated
at 101 recall levels. Recall-by-size bins ground-truth boxes by pixel area and reports the matched
fraction at the operating score threshold.
"""
from __future__ import annotations

import math

import numpy as np


def percentiles(values, ps=(50, 95, 99)) -> dict[str, float]:
    """Nearest-rank percentiles (the value at rank ceil(p/100 * N), 1-based)."""
    v = np.sort(np.asarray(list(values), dtype=np.float64))
    if v.size == 0:
        return {f"p{p:g}": float("nan") for p in ps}
    out = {}
    for p in ps:
        rank = max(1, math.ceil(p / 100 * v.size))
        out[f"p{p:g}"] = float(v[rank - 1])
    return out


def iou_matrix(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Pairwise IoU between boxes a (N,4) and b (M,4), xyxy."""
    a = np.asarray(a, dtype=np.float64).reshape(-1, 4)
    b = np.asarray(b, dtype=np.float64).reshape(-1, 4)
    if a.size == 0 or b.size == 0:
        return np.zeros((a.shape[0], b.shape[0]))
    tl = np.maximum(a[:, None, :2], b[None, :, :2])
    br = np.minimum(a[:, None, 2:4], b[None, :, 2:4])
    inter = np.clip(br - tl, 0, None).prod(axis=2)
    area_a = np.clip(a[:, 2:4] - a[:, :2], 0, None).prod(axis=1)
    area_b = np.clip(b[:, 2:4] - b[:, :2], 0, None).prod(axis=1)
    union = area_a[:, None] + area_b[None, :] - inter
    return np.where(union > 0, inter / np.maximum(union, 1e-12), 0.0)


def match_image(gt: np.ndarray, pred: np.ndarray, iou_thr: float = 0.5):
    """Greedy score-ordered matching for one image.

    gt (G,4) xyxy, pred (P,5) xyxy+score. Returns (tp (P,) bool, matched_gt (P,) int, gt index or -1).
    """
    gt = np.asarray(gt, dtype=np.float64).reshape(-1, 4)
    pred = np.asarray(pred, dtype=np.float64).reshape(-1, 5)
    tp = np.zeros(len(pred), dtype=bool)
    matched_gt = np.full(len(pred), -1, dtype=int)
    if len(gt) == 0 or len(pred) == 0:
        return tp, matched_gt
    ious = iou_matrix(pred[:, :4], gt)
    used = np.zeros(len(gt), dtype=bool)
    for i in np.argsort(-pred[:, 4]):
        j = int(np.argmax(np.where(used, -1.0, ious[i])))
        if ious[i, j] >= iou_thr:
            tp[i] = True
            matched_gt[i] = j
            used[j] = True
    return tp, matched_gt


def ap50(gt_per_image: list[np.ndarray], preds_per_image: list[np.ndarray],
         iou_thr: float = 0.5) -> float:
    """Single-class AP at one IoU threshold, 101-point interpolation. NaN if there is no GT."""
    n_gt = sum(len(g) for g in gt_per_image)
    if n_gt == 0:
        return float("nan")
    scores, tps = [], []
    for gt, pred in zip(gt_per_image, preds_per_image):
        tp, _ = match_image(gt, pred, iou_thr)
        tps.extend(tp.tolist())
        scores.extend(np.asarray(pred).reshape(-1, 5)[:, 4].tolist() if len(pred) else [])
    if not scores:
        return 0.0
    order = np.argsort(-np.asarray(scores))
    tps = np.asarray(tps, dtype=bool)[order]
    tp_cum = np.cumsum(tps)
    fp_cum = np.cumsum(~tps)
    rec = tp_cum / n_gt
    prec = tp_cum / np.maximum(tp_cum + fp_cum, 1e-12)
    # precision envelope, then mean over the 101 recall levels
    prec_env = np.maximum.accumulate(prec[::-1])[::-1]
    levels = np.linspace(0, 1, 101)
    idx = np.searchsorted(rec, levels, side="left")
    ap = 0.0
    for k, i in zip(levels, idx):
        if i < len(prec_env):
            ap += prec_env[i]
    return float(ap / len(levels))


def bin_labels(edges) -> list[str]:
    """['<16^2', '16-32^2', ..., '>=128^2'] for area edges [256, 1024, ...]."""
    roots = [int(round(math.sqrt(e))) for e in edges]
    labels = [f"<{roots[0]}^2"]
    labels += [f"{a}-{b}^2" for a, b in zip(roots, roots[1:])]
    labels.append(f">={roots[-1]}^2")
    return labels


def recall_by_size(gt_per_image: list[np.ndarray], preds_per_image: list[np.ndarray],
                   score_thr: float, edges, iou_thr: float = 0.5) -> dict:
    """Recall per GT-area bin at the operating threshold. Bins from `edges` (pixel areas)."""
    n_bins = len(edges) + 1
    matched = np.zeros(n_bins, dtype=int)
    total = np.zeros(n_bins, dtype=int)
    for gt, pred in zip(gt_per_image, preds_per_image):
        gt = np.asarray(gt, dtype=np.float64).reshape(-1, 4)
        pred = np.asarray(pred, dtype=np.float64).reshape(-1, 5)
        if len(pred):
            pred = pred[pred[:, 4] >= score_thr]
        areas = np.clip(gt[:, 2:4] - gt[:, :2], 0, None).prod(axis=1) if len(gt) else np.array([])
        bins = np.digitize(areas, edges)
        _, matched_gt = match_image(gt, pred, iou_thr)
        hit = np.zeros(len(gt), dtype=bool)
        hit[matched_gt[matched_gt >= 0]] = True
        for b in range(n_bins):
            sel = bins == b
            total[b] += int(sel.sum())
            matched[b] += int((sel & hit).sum())
    labels = bin_labels(edges)
    return {
        "bins": [{"label": labels[b], "area_edge_lo": (edges[b - 1] if b else 0),
                  "area_edge_hi": (edges[b] if b < len(edges) else None),
                  "gt": int(total[b]), "matched": int(matched[b]),
                  "recall": (matched[b] / total[b]) if total[b] else None}
                 for b in range(n_bins)],
        "score_threshold": score_thr,
        "iou_threshold": iou_thr,
    }
