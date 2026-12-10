"""Headless video of a Gazebo world: a camera sensor, a paused world stepped once per frame, ffmpeg.

Each video frame: move the vehicles (GzView.apply) and the camera, step the world by one camera period
(`1 / fps` s of sim time, i.e. `steps` physics iterations), wait for the camera's image, pipe it to ffmpeg. The
result does not depend on how fast the machine renders (CPU llvmpipe in Docker is slow but deterministic).
GUI markers (intent boxes) are not in the image: the camera renders server entities only.
"""
from __future__ import annotations

import struct
import subprocess
import threading
import zlib
from pathlib import Path

import numpy as np

from .models import camera_rig_sdf, rpy_to_quat

CAMERA = "swarm_camera"
TOPIC = "/swarm/camera"


def ffmpeg_cmd(out: str | Path, width: int, height: int, fps: float) -> list[str]:
    return ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
            "-r", f"{fps:g}", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", str(out)]


def image_rgb(width: int, height: int, step: int, data: bytes) -> bytes:
    """Tightly packed RGB rows from a gz Image (rows may be padded to `step` bytes)."""
    if step in (0, width * 3):
        return bytes(data[: width * height * 3])
    a = np.frombuffer(data, np.uint8)[: step * height].reshape(height, step)[:, : width * 3]
    return a.tobytes()


def png_rgb(width: int, height: int, rgb: bytes) -> bytes:
    """A PNG file from tightly packed RGB rows (no imaging library needed)."""
    raw = b"".join(b"\x00" + rgb[r * width * 3:(r + 1) * width * 3] for r in range(height))

    def chunk(tag: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


class Recorder:
    """`frames_dir`: also keep every `frames_every`-th camera image as `f_00001.png`, ... and an index
    `frames.csv` (file, sim time in s) there; the MP4 is written either way."""

    def __init__(self, gz, out: str | Path, width: int = 1280, height: int = 720, fps: float = 10.0,
                 step_size_s: float = 0.004, pose=((0, 0, 100), (0, 0.5, 0)), timeout_s: float = 120.0,
                 frames_dir: str | Path | None = None, frames_every: int = 1):
        self.gz, self.w, self.h, self.fps = gz, width, height, fps
        self.frames_dir = Path(frames_dir) if frames_dir else None
        self.frames_every = max(1, int(frames_every))
        self.saved = 0
        self._index = None
        if self.frames_dir is not None:
            self.frames_dir.mkdir(parents=True, exist_ok=True)
            self._index = open(self.frames_dir / "frames.csv", "w", encoding="utf-8")
            self._index.write("file,video_frame,sim_t_s\n")
        self.steps = max(1, round(1.0 / fps / step_size_s))
        self.timeout = timeout_s
        self.frames = 0
        self._img: tuple[int, int, int, bytes] | None = None
        self._new = threading.Event()
        gz.control(pause=True)
        pos, rpy = pose
        if not gz.create(camera_rig_sdf(CAMERA, TOPIC, width, height, fps), CAMERA, pos, rpy_to_quat(*rpy)):
            raise RuntimeError("could not spawn the camera rig")
        gz.subscribe(TOPIC, "image", "Image", self._on_image)
        self.ff = subprocess.Popen(ffmpeg_cmd(out, width, height, fps), stdin=subprocess.PIPE)
        self.out = Path(out)

    def _on_image(self, msg):
        self._img = (msg.width, msg.height, msg.step, bytes(msg.data))
        self._new.set()

    def camera(self, pos, rpy):
        self.gz.set_poses([(CAMERA, tuple(pos), rpy_to_quat(*rpy))])

    def capture(self, sim_t: float | None = None) -> bool:
        self._new.clear()
        self.gz.control(multi_step=self.steps)
        if not self._new.wait(self.timeout):
            return False
        img = self._img
        stdin = self.ff.stdin
        if img is None or stdin is None:
            return False
        w, h, step, data = img
        if (w, h) != (self.w, self.h):
            return False
        rgb = image_rgb(w, h, step, data)
        stdin.write(rgb)
        self.frames += 1
        if self.frames_dir is not None and self._index is not None and (self.frames - 1) % self.frames_every == 0:
            self.saved += 1
            name = f"f_{self.saved:05d}.png"
            (self.frames_dir / name).write_bytes(png_rgb(w, h, rgb))
            self._index.write(f"{name},{self.frames},{'' if sim_t is None else f'{sim_t:.2f}'}\n")
        return True

    def close(self):
        if self.ff.stdin:
            self.ff.stdin.close()
        self.ff.wait()
        if self._index is not None:
            self._index.close()
        try:
            self.gz.remove(CAMERA)
        except Exception:  # noqa: BLE001
            pass
