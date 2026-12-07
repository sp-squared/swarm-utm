"""Benchmark configuration: configs/detect_bench.yaml -> typed dataclasses."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]

PRECISIONS = ("fp32", "int8")


@dataclass(frozen=True)
class ModelSpec:
    name: str
    family: str            # "yolo" | "rfdetr"
    weights: str | None    # None = the framework downloads its own checkpoint
    imgsz: int | None      # None = native resolution, read from the model config at export


@dataclass(frozen=True)
class DatasetSpec:
    name: str
    root: Path
    fallback: str | None
    eval_split: str
    eval_limit: int        # 0 = all images


@dataclass(frozen=True)
class BenchConfig:
    models: dict[str, ModelSpec]
    precisions: tuple[str, ...]
    dataset: DatasetSpec
    calibration_images: int
    calibration_seed: int
    onnx_calibration_images: int
    score_threshold: float
    nms_iou: float
    zero_shot_map: dict[str, str]
    recall_bins_px: tuple[float, ...]
    latency_warmup: int
    latency_frames: int
    budgets_ms: tuple[float, ...]
    sustained_duration_s: float
    sustained_fps: float
    sustained_window_s: float
    monitor_hz: float
    monitor_backend: str
    out_root: Path

    def model(self, name: str) -> ModelSpec:
        if name not in self.models:
            raise KeyError(f"unknown model {name!r}; config has {sorted(self.models)}")
        return self.models[name]


def _resolve(p: str | Path, root: Path) -> Path:
    p = Path(p)
    return p if p.is_absolute() else root / p


def load_config(path: Path | str, root: Path = ROOT) -> BenchConfig:
    cfg = yaml.safe_load(Path(path).read_text())
    models = {name: ModelSpec(name=name, family=m["family"], weights=m.get("weights"),
                              imgsz=m.get("imgsz"))
              for name, m in cfg["models"].items()}
    for name, m in models.items():
        if m.family not in ("yolo", "rfdetr"):
            raise ValueError(f"model {name}: unknown family {m.family!r}")
    ds = cfg["dataset"]
    pre = cfg.get("preprocess") or {}
    lat = cfg.get("latency") or {}
    sus = cfg.get("sustained") or {}
    mon = cfg.get("monitor") or {}
    cal = cfg.get("calibration") or {}
    precisions = tuple(cfg.get("precisions") or PRECISIONS)
    bad = [p for p in precisions if p not in PRECISIONS]
    if bad:
        raise ValueError(f"unknown precisions {bad}; expected {PRECISIONS}")
    return BenchConfig(
        models=models,
        precisions=precisions,
        dataset=DatasetSpec(name=ds["name"], root=_resolve(ds["root"], root),
                            fallback=ds.get("fallback"), eval_split=ds.get("eval_split", "val"),
                            eval_limit=int(ds.get("eval_limit", 0))),
        calibration_images=int(cal.get("images", 512)),
        calibration_seed=int(cal.get("seed", 0)),
        onnx_calibration_images=int(cal.get("onnx_images", 128)),
        score_threshold=float(pre.get("score_threshold", 0.25)),
        nms_iou=float(pre.get("nms_iou", 0.45)),
        zero_shot_map=dict(cfg.get("zero_shot_map") or {}),
        recall_bins_px=tuple(float(e) for e in cfg["recall_bins_px"]),
        latency_warmup=int(lat.get("warmup", 100)),
        latency_frames=int(lat.get("frames", 3000)),
        budgets_ms=tuple(float(b) for b in lat.get("budgets_ms", (33.3, 66.7))),
        sustained_duration_s=float(sus.get("duration_s", 600)),
        sustained_fps=float(sus.get("fps", 30)),
        sustained_window_s=float(sus.get("window_s", 60)),
        monitor_hz=float(mon.get("hz", 1)),
        monitor_backend=str(mon.get("backend", "auto")),
        out_root=_resolve((cfg.get("output") or {}).get("root", "runs_detect"), root),
    )
