"""Dataset: download, normalize to images/ + COCO annotations, calibration subset.

Default: pathikg/drone-detection-dataset on Hugging Face (real-world drone photos, COCO boxes,
MIT license, no account needed). Fallback: a manual drop-in of DUT-Anti-UAV (or any COCO-formatted
drone dataset) at the same root — see docs/detect_bench.md. Everything is normalized to:

    <root>/images/<split>/...            <root>/annotations/instances_<split>.json
"""
from __future__ import annotations

import json
import random
import shutil
from pathlib import Path

import numpy as np

from .config import BenchConfig

HF_REPO = "pathikg/drone-detection-dataset"
_SPLIT_NAMES = {"train": "train", "valid": "val", "val": "val", "test": "test"}


def ensure_dataset(cfg: BenchConfig) -> Path:
    root = cfg.dataset.root
    if (root / "annotations").is_dir() and any((root / "annotations").glob("*.json")):
        return root
    root.mkdir(parents=True, exist_ok=True)
    try:
        from huggingface_hub import snapshot_download
    except ImportError as e:
        raise RuntimeError(_MANUAL_HELP.format(root=root)) from e
    try:
        snap = Path(snapshot_download(repo_id=HF_REPO, repo_type="dataset"))
        _convert_snapshot(snap, root)
    except Exception as e:
        raise RuntimeError(f"automatic download of {HF_REPO} failed ({e}).\n"
                           + _MANUAL_HELP.format(root=root)) from e
    if not any((root / "annotations").glob("*.json")):
        raise RuntimeError(f"downloaded {HF_REPO} but found no COCO annotations.\n"
                           + _MANUAL_HELP.format(root=root))
    return root


_MANUAL_HELP = """To use a manual dataset instead, place a COCO-formatted drone dataset at {root}:
  {root}/images/<split>/*.jpg  and  {root}/annotations/instances_<split>.json
DUT-Anti-UAV (https://github.com/wangdongdut/DUT-Anti-UAV) works after conversion to COCO."""


def _convert_snapshot(snap: Path, root: Path) -> None:
    """Roboflow-style export (train/valid/test dirs with _annotations.coco.json) -> normalized."""
    ann_files = sorted(snap.rglob("_annotations.coco.json")) or sorted(snap.rglob("*.coco.json"))
    for ann in ann_files:
        split = _SPLIT_NAMES.get(ann.parent.name.lower(), ann.parent.name.lower())
        img_out = root / "images" / split
        img_out.mkdir(parents=True, exist_ok=True)
        coco = json.loads(ann.read_text())
        for img in coco.get("images", []):
            src = ann.parent / img["file_name"]
            if src.exists():
                shutil.copy2(src, img_out / Path(img["file_name"]).name)
                img["file_name"] = f"{split}/{Path(img['file_name']).name}"
        (root / "annotations").mkdir(parents=True, exist_ok=True)
        (root / "annotations" / f"instances_{split}.json").write_text(json.dumps(coco))


def load_coco(ann_json: Path) -> list[dict]:
    """-> [{file, width, height, boxes (G,4) xyxy}] in file order."""
    coco = json.loads(Path(ann_json).read_text())
    by_image: dict[int, list] = {}
    for a in coco.get("annotations", []):
        x, y, w, h = a["bbox"]
        by_image.setdefault(a["image_id"], []).append([x, y, x + w, y + h])
    out = []
    for img in coco.get("images", []):
        boxes = np.array(by_image.get(img["id"], []), dtype=np.float64).reshape(-1, 4)
        out.append({"file": img["file_name"], "width": img.get("width"),
                    "height": img.get("height"), "boxes": boxes})
    return out


def eval_images(cfg: BenchConfig) -> list[dict]:
    root = ensure_dataset(cfg)
    ann = root / "annotations" / f"instances_{cfg.dataset.eval_split}.json"
    if not ann.exists():
        available = sorted(p.stem.replace("instances_", "")
                           for p in (root / "annotations").glob("instances_*.json"))
        raise FileNotFoundError(f"no annotations for split {cfg.dataset.eval_split!r}; "
                                f"available: {available}")
    images = load_coco(ann)
    if cfg.dataset.eval_limit:
        images = images[:cfg.dataset.eval_limit]
    return images


def calibration_dir(cfg: BenchConfig) -> Path:
    """A fixed seeded subset of train images for INT8 calibration (same set for every model)."""
    calib = cfg.out_root / "calib" / "images"
    if calib.is_dir() and any(calib.iterdir()):
        return calib
    root = ensure_dataset(cfg)
    train_ann = root / "annotations" / "instances_train.json"
    split = "train" if train_ann.exists() else cfg.dataset.eval_split
    images = load_coco(root / "annotations" / f"instances_{split}.json")
    rng = random.Random(cfg.calibration_seed)
    picked = rng.sample(images, min(cfg.calibration_images, len(images)))
    calib.mkdir(parents=True, exist_ok=True)
    for img in picked:
        shutil.copy2(root / "images" / img["file"], calib / Path(img["file"]).name)
    return calib


def calibration_yaml(cfg: BenchConfig) -> Path:
    """Dataset YAML for ultralytics INT8 calibration (it reads the `val` split)."""
    calib = calibration_dir(cfg)
    path = cfg.out_root / "calib" / "calib.yaml"
    path.write_text(f"path: {calib.parent}\ntrain: images\nval: images\nnames:\n  0: drone\n")
    return path
