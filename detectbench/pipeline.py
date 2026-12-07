"""The timed path: frame -> resize -> normalize -> inference -> decode -> tracker update.

Every stage is wall-clock timed per frame (perf_counter); TrtBackend synchronizes the GPU inside
infer(), so stage times include the device work. Integrated (PyTorch reference) backends fold
pre/post-processing into one call: their pre/decode stages read 0 and the report marks them.
"""
from __future__ import annotations

import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Iterator

import numpy as np

from .backends import Backend
from .decode import PreMeta

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


@dataclass
class FrameTiming:
    idx: int
    pre_ms: float
    inf_ms: float
    dec_ms: float
    trk_ms: float
    total_ms: float
    n_dets: int
    t_s: float = 0.0  # seconds since the run started (sustained-run windows)

    def as_dict(self) -> dict:
        return asdict(self)


class ImageDirSource:
    """Loops over the images of a directory in sorted order."""

    def __init__(self, directory: Path):
        import cv2  # noqa: F401 - fail early if missing
        self.files = sorted(p for p in Path(directory).iterdir() if p.suffix.lower() in IMG_EXTS)
        if not self.files:
            raise FileNotFoundError(f"no images in {directory}")

    def frames(self, n: int) -> Iterator[np.ndarray]:
        import cv2
        for i in range(n):
            img = cv2.imread(str(self.files[i % len(self.files)]))
            if img is None:
                raise ValueError(f"could not read {self.files[i % len(self.files)]}")
            yield img


class VideoSource:
    """Loops a video file (the dataset's clips double as latency sources)."""

    def __init__(self, path: Path):
        import cv2
        self.cap = cv2.VideoCapture(str(path))
        if not self.cap.isOpened():
            raise FileNotFoundError(f"could not open video {path}")

    def frames(self, n: int) -> Iterator[np.ndarray]:
        import cv2
        for _ in range(n):
            ok, frame = self.cap.read()
            if not ok:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)  # loop
                ok, frame = self.cap.read()
                if not ok:
                    raise ValueError("video source ended and could not loop")
            yield frame


def make_source(path: Path):
    path = Path(path)
    if path.is_dir():
        return ImageDirSource(path)
    return VideoSource(path)


def run_pipeline(backend: Backend, pre_fn: Callable, decode_fn: Callable, source,
                 n_frames: int, tracker=None, pace_fps: float | None = None,
                 on_frame: Callable | None = None,
                 max_duration_s: float | None = None) -> list[FrameTiming]:
    """Run n_frames through the full path. on_frame(idx, frame, dets) is called after decode.
    Stops early once max_duration_s of wall time has passed (sustained runs are time-bounded)."""
    timings: list[FrameTiming] = []
    period = 1.0 / pace_fps if pace_fps else None
    run_start = time.perf_counter()
    for idx, frame in enumerate(source.frames(n_frames)):
        t_start = time.perf_counter()
        if max_duration_s is not None and t_start - run_start > max_duration_s:
            break
        if backend.integrated:
            t1 = time.perf_counter()
            dets = backend.infer_frame(frame)
            t2 = t3 = time.perf_counter()
            pre_ms = dec_ms = 0.0
        else:
            blob, meta = pre_fn(frame)
            t1 = time.perf_counter()
            raw = backend.infer(blob)
            t2 = time.perf_counter()
            dets = decode_fn(raw, meta)
            t3 = time.perf_counter()
            pre_ms = (t1 - t_start) * 1e3
            dec_ms = (t3 - t2) * 1e3
        inf_ms = (t2 - t1) * 1e3
        trk_ms = 0.0
        if tracker is not None:
            tracker.update(dets)
            trk_ms = (time.perf_counter() - t3) * 1e3
        total_ms = (time.perf_counter() - t_start) * 1e3
        if on_frame is not None:
            on_frame(idx, frame, dets)
        timings.append(FrameTiming(idx, pre_ms, inf_ms, dec_ms, trk_ms, total_ms, len(dets),
                                   t_s=t_start - run_start))
        if period is not None:
            time.sleep(max(0.0, period - (time.perf_counter() - t_start)))
    return timings
