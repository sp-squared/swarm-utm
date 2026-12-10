"""WebSocket server for the CesiumJS page, plus a static server for the page itself.

Replay: each client has its own playback (play / pause / seek / speed) over a finished run's `Scene`.
Live: `CesiumTap` (a `TwinLog` tap, run_twin.py --cesium) feeds a `Scene`; every client gets the same frames, a
little behind the newest data so the 1 Hz estimates can be interpolated.
The page needs a Cesium ion token (CESIUM_ION_TOKEN) and, for Google tiles through ion, nothing else; it is served
from `/config.json` to the local browser only. The server binds to 127.0.0.1 unless told otherwise.
"""
from __future__ import annotations

import asyncio
import json
import os
import queue
import threading
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from ..viz.scene import EVENT_TOPICS, INTENT_TOPIC, Scene
from . import protocol

WEB_DIR = Path(__file__).with_name("web")
LIVE_TOPICS = ("/twin/state", "/plant/truth", "/twin/prediction", *EVENT_TOPICS)


# ------------------------------------------------------------------ static page
def page_config(ws_port: int) -> dict:
    return {"ionToken": os.environ.get("CESIUM_ION_TOKEN", ""), "googleMapsApiKey": os.environ.get("GOOGLE_MAPS_API_KEY", ""),
            "wsPort": ws_port, "cesiumVersion": os.environ.get("CESIUM_VERSION", "1")}


class _PageHandler(SimpleHTTPRequestHandler):
    ws_port = 8765

    def do_GET(self):  # noqa: N802
        if self.path.split("?")[0] == "/config.json":
            body = json.dumps(page_config(self.ws_port)).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            super().do_GET()

    def log_message(self, *a):  # quiet
        pass


def start_page_server(host: str, port: int, ws_port: int) -> ThreadingHTTPServer:
    handler = type("PageHandler", (_PageHandler,), {"ws_port": ws_port})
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

    def __init__(self, scene: Scene, speed: float = 1.0):
        self.scene, self.speed, self.playing = scene, protocol.clamp_speed(speed), True
        self.t0, self.t1 = scene.span()
        self.t = self.t0
        self.last_t = self.t0 - 1e-6

    def command(self, c: dict):
        k = c["cmd"]
        if k == "play":
            self.playing = True
            if self.t >= self.t1:
                self.t = self.t0
        elif k == "pause":
            self.playing = False
        elif k == "restart":
            self.t, self.playing = self.t0, True
        elif k == "seek" and "t" in c:
            self.t = min(max(c["t"], self.t0), self.t1)
            self.last_t = self.t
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
        return f


async def _serve_replay(ws, scene: Scene, fps: float, speed: float, air_hello: dict):
    pb = Playback(scene, speed)
    await ws.send(protocol.dumps(air_hello))
    sender = asyncio.ensure_future(_recv_commands(ws, pb))
    dt, next_box, tick = 1.0 / fps, -1.0, time.monotonic()
    try:
        while True:
            f = pb.frame()
            await ws.send(protocol.dumps(protocol.frame_msg(f)))
            if f.t >= next_box:
                await ws.send(protocol.dumps(protocol.boxes_msg(f.t, f.intents)))
                next_box = f.t + 1.0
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


async def _serve_live(ws, hub: "LiveHub", air_hello: dict):
    await ws.send(protocol.dumps(air_hello))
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


async def serve_replay(scene: Scene, host: str, port: int, fps: float = 20.0, speed: float = 1.0, ready=None):
    air_hello = protocol.hello(scene.air, scene.span(), "replay", fps)    # type: ignore[arg-type]
    async with _serve_fn()(lambda ws: _serve_replay(ws, scene, fps, speed, air_hello), host, port):
        if ready:
            ready.set()
        await asyncio.Future()


async def serve_live(scene: Scene, tap: CesiumTap, host: str, port: int, fps: float = 20.0, ready=None):
    hub = LiveHub(scene, tap, fps)
    air_hello = protocol.hello(scene.air, (0.0, 0.0), "live", fps)         # type: ignore[arg-type]
    async with _serve_fn()(lambda ws: _serve_live(ws, hub, air_hello), host, port):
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
