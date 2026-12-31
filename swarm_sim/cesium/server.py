"""WebSocket server for the CesiumJS page, plus a static server for the page itself.

Replay: each client has its own playback (play / pause / seek / speed) over a finished run's `Scene`.
Live: `CesiumTap` (a `TwinLog` tap, run_twin.py --cesium) feeds a `Scene`; every client gets the same frames, a
little behind the newest data so the 1 Hz estimates can be interpolated.
The page needs a Cesium ion token (CESIUM_ION_TOKEN) and, for Google tiles through ion, nothing else; it is served
from `/config.json` to the local browser only. The server binds to 127.0.0.1 unless told otherwise.
"""
from __future__ import annotations

import asyncio
import datetime as dt
import json
import os
import queue
import re
import secrets
import shutil
import subprocess
import threading
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from ..viz.scene import EVENT_TOPICS, INTENT_TOPIC, Scene, VehicleView
from . import protocol

WEB_DIR = Path(__file__).with_name("web")
LIVE_TOPICS = ("/twin/state", "/plant/truth", "/twin/telemetry", "/twin/prediction", *EVENT_TOPICS)


# ------------------------------------------------------------------ static page
MAX_FRAME_BYTES = 40_000_000
_SESSION = re.compile(r"^rec_\d{8}_\d{6}$")


def page_config(ws_port: int, rec_key: str = "") -> dict:
    return {"ionToken": os.environ.get("CESIUM_ION_TOKEN", ""), "googleMapsApiKey": os.environ.get("GOOGLE_MAPS_API_KEY", ""),
            "wsPort": ws_port, "cesiumVersion": os.environ.get("CESIUM_VERSION", "1"),
            "recording": bool(rec_key), "recKey": rec_key}


def encode_video(frames_dir: Path, fps: float, out: Path) -> str | None:
    """MP4 from frame_00001.png (or .jpg) ... with ffmpeg; None (frames are kept) if ffmpeg is missing or fails."""
    ff = shutil.which("ffmpeg")
    if ff is None:
        return None
    ext = "jpg" if any(frames_dir.glob("frame_*.jpg")) else "png"
    cmd = [ff, "-y", "-loglevel", "error", "-framerate", f"{fps:g}", "-i", str(frames_dir / f"frame_%05d.{ext}"),
           "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", str(out)]
    return str(out) if subprocess.run(cmd, check=False).returncode == 0 else None


class _PageHandler(SimpleHTTPRequestHandler):
    ws_port = 8765
    rec_dir: Path | None = None
    rec_key = ""

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):  # noqa: N802
        if self.path.split("?")[0] == "/config.json":
            self._json(page_config(self.ws_port, self.rec_key if self.rec_dir else ""))
        else:
            super().do_GET()

    def do_POST(self):  # noqa: N802
        """Recording: /rec/start, /rec/frame?s=<session>&n=<number> (PNG or JPEG body), /rec/finish?s=<session>&fps=<fps>.
        Needs the per-run key from /config.json, which other websites cannot read."""
        path, _, query = self.path.partition("?")
        q = dict(kv.split("=", 1) for kv in query.split("&") if "=" in kv)
        if self.rec_dir is None or not secrets.compare_digest(self.headers.get("X-Rec-Key", ""), self.rec_key):
            return self._json({"error": "recording is off or the key is wrong"}, 403)
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_FRAME_BYTES:
            return self._json({"error": "frame too large"}, 413)
        body = self.rfile.read(n) if n else b""
        if path == "/rec/start":
            name = "rec_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S")
            (self.rec_dir / name).mkdir(parents=True, exist_ok=True)
            return self._json({"session": name, "dir": str((self.rec_dir / name).resolve())})
        sess = q.get("s", "")
        if not _SESSION.match(sess) or not (self.rec_dir / sess).is_dir():
            return self._json({"error": "unknown session"}, 400)
        if path == "/rec/frame":
            ext = "png" if body.startswith(b"\x89PNG") else "jpg" if body.startswith(b"\xff\xd8\xff") else None
            if not re.fullmatch(r"\d{1,6}", q.get("n", "")) or ext is None:
                return self._json({"error": "bad frame"}, 400)
            (self.rec_dir / sess / f"frame_{int(q['n']):05d}.{ext}").write_bytes(body)
            return self._json({"ok": True})
        if path == "/rec/finish":
            try:
                fps = min(max(float(q.get("fps", "15")), 1.0), 120.0)
            except ValueError:
                return self._json({"error": "bad fps"}, 400)
            d = self.rec_dir / sess
            mp4 = encode_video(d, fps, d / "cesium.mp4")
            return self._json({"ok": True, "dir": str(d.resolve()), "frames": len(list(d.glob("frame_*.png"))) + len(list(d.glob("frame_*.jpg"))),
                               "mp4": mp4, "note": None if mp4 else "no ffmpeg (or it failed): the frames are kept"})
        return self._json({"error": "not found"}, 404)

    def log_message(self, *a):  # quiet
        pass


def start_page_server(host: str, port: int, ws_port: int, rec_dir: Path | str | None = None) -> ThreadingHTTPServer:
    """The page, /config.json and (with `rec_dir`) the frame-recording endpoints."""
    handler = type("PageHandler", (_PageHandler,), {
        "ws_port": ws_port, "rec_dir": Path(rec_dir) if rec_dir else None, "rec_key": secrets.token_urlsafe(16)})
    srv = ThreadingHTTPServer((host, port), partial(handler, directory=str(WEB_DIR)))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


# ------------------------------------------------------------------ live input
class CesiumTap:
    """TwinLog tap: queue the messages the viewer needs, plus each new or closed plan version."""

    def __init__(self, twin=None):
        from ..gz.live import VersionStream
        self.q: queue.Queue = queue.Queue()
        self.twin, self.versions = twin, VersionStream()

    def __call__(self, topic: str, t: float, msg: dict):
        if topic not in LIVE_TOPICS:
            return
        if topic == "/twin/state" and self.twin is not None:
            for v in self.versions.changed(self.twin.intent_versions):
                self.q.put((INTENT_TOPIC, t, v))
        self.q.put((topic, t, msg))


# ------------------------------------------------------------------ websocket server
class ReplaySource:
    mode = "replay"

    def __init__(self, scene: Scene):
        self.scene = scene

    def span(self):
        return self.scene.span()


class Playback:
    """One client's clock over a replayed scene."""

    def __init__(self, scene: Scene, speed: float = 1.0, t_start: float | None = None):
        """t_start: where the timeline begins. None = the first logged sample. An earlier time (0 s) adds a
        lead-in: each drone is drawn on its first logged position (its pad) until its own data starts."""
        self.scene, self.speed, self.playing = scene, protocol.clamp_speed(speed), True
        s0, self.t1 = scene.span()
        self.t0 = s0 if t_start is None else min(max(t_start, 0.0), self.t1)
        self.preroll = self.t0 < s0
        self.t = self.t0
        self.last_t = self.t0 - 1e-6
        self.dirty = False                      # the clock jumped: boxes are due again

    def command(self, c: dict):
        k = c["cmd"]
        if k == "play":
            self.playing = True
            if self.t >= self.t1:
                self.t, self.dirty = self.t0, True
                self.last_t = self.t0 - 1e-6
        elif k == "pause":
            self.playing = False
        elif k == "restart":
            self.t, self.playing, self.dirty = self.t0, True, True
            self.last_t = self.t0 - 1e-6
        elif k == "seek" and "t" in c:
            self.t = min(max(c["t"], self.t0), self.t1)
            self.last_t, self.dirty = self.t, True
        elif k == "speed" and "speed" in c:
            self.speed = protocol.clamp_speed(c["speed"])

    def step(self, dt: float):
        if self.playing:
            self.t = min(self.t + dt * self.speed, self.t1)
            if self.t >= self.t1:
                self.playing = False

    def frame(self):
        f = self.scene.frame(self.t, since=self.last_t)
        self.last_t = self.t
        if self.preroll:
            for vid, ts in self.scene.est.t.items():
                if ts and self.t < ts[0] and vid not in f.vehicles:
                    f.vehicles[vid] = VehicleView(vid, np.array(self.scene.est.p[vid][0], float), np.zeros(3), True)
        return f


async def _serve_replay(ws, scene: Scene, fps: float, speed: float, air_hello: dict, layers: list | None = None,
                        t_start: float | None = None, after_hello: tuple[str, ...] = ()):
    pb = Playback(scene, speed, t_start)
    await ws.send(protocol.dumps(air_hello))
    for text in after_hello:
        await ws.send(text)
    for ls in layers or []:
        await ws.send(protocol.dumps(protocol.layers_msg(ls)))
    sender = asyncio.ensure_future(_recv_commands(ws, pb))
    dt, next_box, tick = 1.0 / fps, -1.0, time.monotonic()
    try:
        while True:
            f = pb.frame()
            if pb.dirty:
                next_box, pb.dirty = -1.0, False
            if f.t >= next_box:                      # boxes first: a frame then arrives with its boxes in place
                await ws.send(protocol.dumps(protocol.boxes_msg(f.t, f.intents)))
                next_box = f.t + 1.0
            await ws.send(protocol.dumps(protocol.frame_msg(f)))
            await ws.send(protocol.dumps({"type": "clock", "t": round(pb.t, 3), "playing": pb.playing,
                                          "speed": pb.speed}))
            pb.step(dt)
            tick += dt
            await asyncio.sleep(max(0.0, tick - time.monotonic()))
            if tick < time.monotonic() - 1.0:
                tick = time.monotonic()
    finally:
        sender.cancel()


async def _recv_commands(ws, pb: Playback):
    async for text in ws:
        c = protocol.parse_command(text) if isinstance(text, str) else None
        if c:
            pb.command(c)


async def _serve_live(ws, hub: "LiveHub", air_hello: dict, after_hello: tuple[str, ...] = ()):
    await ws.send(protocol.dumps(air_hello))
    for text in after_hello:
        await ws.send(text)
    hub.clients.add(ws)
    try:
        await ws.wait_closed()
    finally:
        hub.clients.discard(ws)


class LiveHub:
    """Feeds a Scene from the tap's queue and broadcasts frames at `fps`, `lag_s` behind the newest data."""

    def __init__(self, scene: Scene, tap: CesiumTap, fps: float, lag_s: float = 2.0):
        self.scene, self.tap, self.fps, self.lag = scene, tap, fps, lag_s
        self.clients: set = set()
        self.latest = float("-inf")
        self.t = float("-inf")
        self.stop = False

    def _drain(self):
        while True:
            try:
                topic, t, msg = self.tap.q.get_nowait()
            except queue.Empty:
                return
            self.scene.feed(topic, t, msg)
            if topic in ("/twin/state", "/plant/truth"):
                self.latest = max(self.latest, t)

    def play_t(self, dt: float) -> float | None:
        """The time to draw next: run at wall speed, no closer than `lag` to the newest data, catch up when late."""
        if self.latest == float("-inf"):
            return None
        target = self.latest - self.lag
        if self.t == float("-inf") or target - self.t > 4 * self.lag:
            self.t = target
        else:
            rate = 1.5 if target - self.t > 1.5 * self.lag else 1.0
            self.t = max(self.t, min(self.t + dt * rate, target))
        return self.t

    async def run(self):
        dt, next_box, tick = 1.0 / self.fps, -1.0, time.monotonic()
        last = -1e-6
        while not self.stop:
            self._drain()
            t = self.play_t(dt)
            if t is not None and self.clients:
                f = self.scene.frame(t, since=last)
                last = t
                msgs = [protocol.dumps(protocol.frame_msg(f))]
                if t >= next_box:
                    msgs.append(protocol.dumps(protocol.boxes_msg(t, f.intents)))
                    next_box = t + 1.0
                for ws in list(self.clients):
                    try:
                        for m in msgs:
                            await ws.send(m)
                    except Exception:  # noqa: BLE001  (closed: dropped on its handler's exit)
                        self.clients.discard(ws)
            tick += dt
            await asyncio.sleep(max(0.0, tick - time.monotonic()))
            if tick < time.monotonic() - 1.0:
                tick = time.monotonic()


def _serve_fn():
    try:
        from websockets.asyncio.server import serve
    except ImportError:                                   # websockets < 13
        from websockets import serve  # type: ignore[no-redef]
    return serve


def _after_hello(scene: Scene) -> tuple[str, ...]:
    """Messages sent once after hello: the buildings (encoded once, shared by every client)."""
    return () if scene.air is None else (protocol.dumps(protocol.buildings_msg(scene.air)),)


async def serve_replay(scene: Scene, host: str, port: int, fps: float = 20.0, speed: float = 1.0, ready=None,
                       layers: list | None = None, t_start: float | None = None):
    span = Playback(scene, speed, t_start)
    air_hello = protocol.hello(scene.air, (span.t0, span.t1), "replay", fps)    # type: ignore[arg-type]
    extra = (*_after_hello(scene), protocol.dumps(protocol.events_msg(scene.events, scene.los)))
    async with _serve_fn()(lambda ws: _serve_replay(ws, scene, fps, speed, air_hello, layers, t_start, extra), host, port):
        if ready:
            ready.set()
        await asyncio.Future()


async def serve_live(scene: Scene, tap: CesiumTap, host: str, port: int, fps: float = 20.0, ready=None):
    hub = LiveHub(scene, tap, fps)
    air_hello = protocol.hello(scene.air, (0.0, 0.0), "live", fps)         # type: ignore[arg-type]
    extra = _after_hello(scene)
    async with _serve_fn()(lambda ws: _serve_live(ws, hub, air_hello, extra), host, port):
        if ready:
            ready.set()
        await hub.run()


def start_live_thread(scene: Scene, tap: CesiumTap, host: str, port: int, fps: float = 20.0) -> threading.Thread:
    """Run the live server in a background thread (for run_twin.py --cesium); returns once it is listening."""
    ready = threading.Event()
    th = threading.Thread(target=lambda: asyncio.run(serve_live(scene, tap, host, port, fps, ready)), daemon=True)
    th.start()
    ready.wait(10)
    return th
