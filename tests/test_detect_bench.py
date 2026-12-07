"""Detection benchmark: metric math, decoders, monitor parsing, report sanity. Pure Python (numpy
only); no cv2, torch, TensorRT or supervision needed, so these run in the eval container."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from detectbench.config import load_config  # noqa: E402
from detectbench.decode import (PreMeta, decode_detr, decode_yolo_end2end,  # noqa: E402
                                decode_yolo_raw, nms)
from detectbench.metrics import ap50, bin_labels, percentiles, recall_by_size  # noqa: E402
from detectbench.models import COCO_CLASSES  # noqa: E402
from detectbench.monitor import Monitor, parse_tegrastats  # noqa: E402
from detectbench.report import render, sanity_checks  # noqa: E402

KEEP = {"airplane", "bird", "kite"}
AIRPLANE, BIRD, PERSON = 4, 14, 0
IDENT = PreMeta(orig_w=640, orig_h=640, in_w=640, in_h=640, scale_x=1.0, scale_y=1.0)


def test_config_loads():
    cfg = load_config(ROOT / "configs/detect_bench.yaml")
    assert set(cfg.models) == {"yolo26n", "yolo26s", "rfdetr_nano"}
    assert cfg.precisions == ("fp32", "int8")
    assert cfg.dataset.root.is_absolute()
    assert len(cfg.recall_bins_px) == 4
    assert cfg.zero_shot_map["airplane"] == "drone"
    assert cfg.sustained_duration_s == 600


def test_percentiles_nearest_rank():
    p = percentiles(range(1, 101))
    assert (p["p50"], p["p95"], p["p99"]) == (50.0, 95.0, 99.0)
    assert math.isnan(percentiles([])["p50"])


def test_nms_keeps_disjoint_suppresses_overlap():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [20, 20, 30, 30]], dtype=float)
    keep = nms(boxes, np.array([0.9, 0.8, 0.7]), 0.5)
    assert keep == [0, 2]


def test_decode_yolo_raw_zero_shot_and_nms():
    # (1, 4+80, 3): three anchors, channels-first like the TensorRT export
    raw = np.zeros((1, 84, 3))
    raw[0, :4, 0] = [50, 50, 20, 20]          # airplane 0.9 at (40,40,60,60)
    raw[0, 4 + AIRPLANE, 0] = 0.9
    raw[0, :4, 1] = [52, 52, 20, 20]          # bird 0.8, overlaps anchor 0 -> suppressed
    raw[0, 4 + BIRD, 1] = 0.8
    raw[0, :4, 2] = [200, 200, 10, 10]        # person 0.95 -> dropped by the zero-shot map
    raw[0, 4 + PERSON, 2] = 0.95
    dets = decode_yolo_raw(raw, IDENT, 0.25, 0.45, keep_names=KEEP)
    assert dets.shape == (1, 6)
    assert np.allclose(dets[0, :4], [40, 40, 60, 60])
    assert dets[0, 4] == pytest.approx(0.9)
    assert dets[0, 5] == 0  # drone


def test_decode_yolo_end2end():
    raw = np.array([[[10, 10, 50, 50, 0.9, AIRPLANE], [60, 60, 80, 80, 0.1, BIRD]]])
    dets = decode_yolo_end2end(raw, IDENT, 0.25, keep_names=KEEP)
    assert dets.shape == (1, 6) and dets[0, 5] == 0


def test_decode_detr_maps_coords_and_classes():
    meta = PreMeta(orig_w=640, orig_h=480, in_w=384, in_h=384,
                   scale_x=384 / 640, scale_y=384 / 480)
    logits = np.full((1, 2, 91), -10.0)      # rfdetr: sparse COCO 91-id space
    logits[0, 0, 5] = 10.0                   # airplane = id 5 in the 91-id space
    logits[0, 1, 1] = 10.0                   # person = id 1 -> dropped by the zero-shot map
    outputs = {"dets": np.array([[[0.5, 0.5, 0.25, 0.25], [0.1, 0.1, 0.05, 0.05]]]),
               "labels": logits}
    dets = decode_detr(outputs, meta, 0.25, keep_names=KEEP)
    assert dets.shape == (1, 6)
    assert np.allclose(dets[0, :4], [240, 180, 400, 300], atol=1e-6)
    assert dets[0, 5] == 0


def test_ap50_perfect_and_half():
    gt = [np.array([[0, 0, 10, 10], [100, 100, 120, 120]], dtype=float)]
    perfect = [np.array([[0, 0, 10, 10, 0.9], [100, 100, 120, 120, 0.8]])]
    assert ap50(gt, perfect) == pytest.approx(1.0)
    half = [np.array([[0, 0, 10, 10, 0.9], [300, 300, 310, 310, 0.8]])]
    assert ap50(gt, half) == pytest.approx(51 / 101)  # recall 0.5 at precision 1
    assert math.isnan(ap50([np.zeros((0, 4))], [np.zeros((0, 5))]))


def test_recall_by_size_bins():
    gt = [np.array([[0, 0, 5, 5], [50, 50, 100, 100]], dtype=float)]  # areas 25, 2500
    preds = [np.array([[50, 50, 100, 100, 0.9]])]                     # only the big one matched
    r = recall_by_size(gt, preds, 0.25, [100, 10000])
    assert [b["label"] for b in r["bins"]] == ["<10^2", "10-100^2", ">=100^2"]
    assert [b["recall"] for b in r["bins"]] == [0.0, 1.0, None]
    assert [b["gt"] for b in r["bins"]] == [1, 1, 0]


def test_bin_labels():
    assert bin_labels([256, 1024, 4096, 16384]) == ["<16^2", "16-32^2", "32-64^2",
                                                    "64-128^2", ">=128^2"]


def test_parse_tegrastats():
    line = ("12-06-2026 01:23:45 RAM 3214/7620MB (lfb 100x4MB) SWAP 0/3810MB (cached 0MB) "
            "CPU [10%@1510,8%@1510] EMC_FREQ 0% GR3D_FREQ 42% CPU@48.5C GPU@47.2C "
            "thermal@48.2C POM_5V_IN 5213mW/5213mW")
    rec = parse_tegrastats(line)
    assert rec["ram_used_mb"] == 3214 and rec["ram_total_mb"] == 7620
    assert rec["gpu_util_pct"] == 42
    assert rec["cpu_temp_c"] == 48.5 and rec["gpu_temp_c"] == 47.2
    assert rec["power_mw"] == 5213


def test_monitor_summary_peaks():
    mon = Monitor(backend="psutil")
    mon.records = [{"rss_mb": 100.0}, {"rss_mb": 250.0, "gpu_temp_c": 61.0}]
    s = mon.summary()
    assert s["rss_peak_mb"] == 250.0 and s["gpu_temp_max_c"] == 61.0
    assert s["samples"] == 2


def _lat(p50, p95, p99, frames=3000):
    return {"kind": "latency", "model": "m", "precision": "fp32",
            "stats": {"frames": frames, "deadline_misses": {"33.3ms": 0}, "fps_mean": 30.0,
                      **{s: {"p50": p50, "p95": p95, "p99": p99, "max": p99, "mean": p50}
                         for s in ("pre_ms", "inf_ms", "dec_ms", "trk_ms", "total_ms")}},
            "backend": {}, "memory": {}}


def _acc(map50, n_gt=10):
    return {"kind": "accuracy", "model": "m", "precision": "fp32", "map50": map50,
            "n_gt": n_gt, "n_images": 10, "zero_shot": True,
            "recall_by_size": {"bins": [{"label": "<16^2", "gt": 4, "matched": 1,
                                         "recall": 0.25, "area_edge_lo": 0,
                                         "area_edge_hi": 256}],
                               "score_threshold": 0.25, "iou_threshold": 0.5}}


def test_sanity_checks_catches_disorder_and_int8_gain():
    bad = {("m", "fp32"): {"latency": _lat(10, 5, 20), "accuracy": _acc(0.5)},
           ("m", "int8"): {"accuracy": _acc(0.6)}}
    warnings = sanity_checks(bad)
    assert any("out of order" in w for w in warnings)
    assert any("beats FP32" in w for w in warnings)
    good = {("m", "fp32"): {"latency": _lat(5, 10, 20), "accuracy": _acc(0.5)},
            ("m", "int8"): {"accuracy": _acc(0.48)}}
    assert sanity_checks(good) == []


def test_render_contains_tables(cfg=None):
    cfg = load_config(ROOT / "configs/detect_bench.yaml")
    rows = {("m", "fp32"): {"latency": _lat(5, 10, 20), "accuracy": _acc(0.5)}}
    md = render(rows, cfg)
    assert "| model | precision | p50 | p95 | p99 |" in md
    assert "zero-shot" in md
    assert "| m | fp32 |" in md
