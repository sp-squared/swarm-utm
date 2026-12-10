"""CesiumJS viewer: JSON protocol, per-client playback, the WebSocket server (replay and live), the page config."""
import asyncio
import json
import math
import sys
import urllib.request
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.cesium import protocol  # noqa: E402
from swarm_sim.cesium.server import CesiumTap, LiveHub, Playback, page_config, start_page_server  # noqa: E402
from swarm_sim.osm import read_osm  # noqa: E402
from swarm_sim.viz.scene import IntentView, Scene  # noqa: E402

HUBS = [{"name": "west_depot", "x": -230, "y": -120, "pads": 6}, {"name": "east_depot", "x": 255, "y": 255, "pads": 4}]


@pytest.fixture(scope="module")
def air():
    return read_osm(ROOT / "tests/fixtures/mini_town.osm", hubs=HUBS)


def make_scene(air, n=11):
    """One drone flying east at 10 m/s, climbing 1 m/s; state at 1 Hz."""
    sc = Scene(air)
    for k in range(n):
        sc.feed("/twin/state", float(k), {"vehicles": {"0": {"pos": [10.0 * k, 0.0, float(k)], "vel": [10.0, 0.0, 1.0],
                                                           "conforming": k < 8}}})
    sc.feed("/twin/alert", 5.0, {"kind": "test", "vid": 0, "detail": "x"})
    return sc


def test_hello_has_world_and_hubs(air):
    h = protocol.hello(air, (0.0, 10.0), "replay", 20)
    assert h["type"] == "hello" and h["world"] == air.name and h["mode"] == "replay"
    assert abs(h["origin"]["lat"] - air.origin["lat"]) < 1e-12 and len(h["hubs"]) == 2
    assert h["hubs"][0]["pads"] and len(h["bounds_m"]) == 4
    json.loads(protocol.dumps(h))


def test_frame_message_yaw_conformance_and_truth(air):
    sc = make_scene(air)
    f = sc.frame(3.5)
    m = protocol.frame_msg(f)
    v = m["veh"][0]
    assert v["id"] == 0 and v["ok"] is True and v["p"] == pytest.approx([35.0, 0.0, 3.5], abs=0.01)
    assert v["yaw"] == pytest.approx(0.0, abs=1e-6)                      # flying east
    assert protocol.frame_msg(sc.frame(9.0))["veh"][0]["ok"] is False
    sc.feed("/plant/truth", 4.0, {"vehicles": {"0": [40.5, 1.0, 4.0]}})
    sc.feed("/plant/truth", 5.0, {"vehicles": {"0": [50.5, 1.0, 5.0]}})
    assert protocol.frame_msg(sc.frame(4.5))["veh"][0]["p"] == pytest.approx([45.5, 1.0, 4.5], abs=0.01)


def test_slow_vehicle_has_no_yaw():
    assert protocol.yaw_of([0.1, 0.2, 5.0]) is None
    assert protocol.yaw_of([0.0, 3.0, 0.0]) == pytest.approx(math.pi / 2)


def test_boxes_message_caps_and_filters():
    iv = [IntentView(i % 3, np.zeros(3), np.ones(3), i % 2 == 0, "en_route", "admitted") for i in range(600)]
    m = protocol.boxes_msg(1.0, iv)
    assert len(m["b"]) == protocol.MAX_BOXES
    assert all(b["cert"] for b in protocol.boxes_msg(1.0, iv, certified_only=True)["b"])


def test_parse_command_rejects_junk():
    assert protocol.parse_command('{"cmd":"seek","t":12}') == {"cmd": "seek", "t": 12.0}
    assert protocol.parse_command('{"cmd":"rm -rf"}') is None
    assert protocol.parse_command("not json") is None
    assert protocol.parse_command('{"cmd":"speed","speed":"fast"}') is None
    assert protocol.parse_command('{"cmd":"seek","t":1e999}') is None
    assert protocol.clamp_speed(1e6) == 32.0 and protocol.clamp_speed(0) == 0.1


def test_playback_controls(air):
    pb = Playback(make_scene(air), speed=2.0)
    assert pb.t == 0.0 and pb.playing
    pb.step(1.0)
    assert pb.t == pytest.approx(2.0)
    pb.command({"cmd": "pause"})
    pb.step(1.0)
    assert pb.t == pytest.approx(2.0)
    pb.command({"cmd": "seek", "t": 99.0})
    assert pb.t == pb.t1
    pb.command({"cmd": "play"})                         # at the end: play restarts
    assert pb.t == pb.t0 and pb.playing
    pb.command({"cmd": "speed", "speed": 4})
    pb.step(0.5)
    assert pb.t == pytest.approx(2.0)
    ev = [e for e in Playback(make_scene(air)).scene.frame(6.0, since=4.0).events]
    assert len(ev) == 1                                  # the alert at t = 5 s, once


def test_page_config_and_http(monkeypatch):
    monkeypatch.setenv("CESIUM_ION_TOKEN", "tok123")
    monkeypatch.delenv("GOOGLE_MAPS_API_KEY", raising=False)
    assert page_config(9000)["ionToken"] == "tok123" and page_config(9000)["wsPort"] == 9000
    srv = start_page_server("127.0.0.1", 0, 9000)
    try:
        port = srv.server_address[1]
        cfg = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/config.json").read())
        assert cfg["ionToken"] == "tok123" and cfg["wsPort"] == 9000
        html = urllib.request.urlopen(f"http://127.0.0.1:{port}/").read().decode()
        assert "cesiumContainer" in html
        assert b"createGooglePhotorealistic3DTileset" in urllib.request.urlopen(f"http://127.0.0.1:{port}/app.js").read()
    finally:
        srv.shutdown()


websockets = pytest.importorskip("websockets")


def test_replay_server_end_to_end(air):
    from websockets.asyncio.client import connect

    from swarm_sim.cesium.server import serve_replay

    import socket
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]

    async def session():
        ready = asyncio.Event()
        srv = asyncio.ensure_future(serve_replay(make_scene(air), "127.0.0.1", port, 50.0, 4.0, ready))
        await asyncio.wait_for(ready.wait(), 5)
        got = {"hello": 0, "frame": 0, "boxes": 0, "clock": 0}
        last_t = -1.0
        async with connect(f"ws://127.0.0.1:{port}") as ws:
            first = json.loads(await asyncio.wait_for(ws.recv(), 5))
            assert first["type"] == "hello" and first["mode"] == "replay" and first["span"] == [0.0, 10.0]
            await ws.send(json.dumps({"cmd": "seek", "t": 6}))
            for _ in range(60):
                m = json.loads(await asyncio.wait_for(ws.recv(), 5))
                got[m["type"]] = got.get(m["type"], 0) + 1
                if m["type"] == "frame":
                    last_t = m["t"]
                    if m["t"] >= 9.9:
                        break
        srv.cancel()
        await asyncio.gather(srv, return_exceptions=True)
        return got, last_t

    got, last_t = asyncio.run(session())
    assert got["frame"] > 3 and got["clock"] > 3 and last_t >= 6.0


def test_live_hub_clock_and_feed(air):
    tap = CesiumTap()
    sc = Scene(air)
    hub = LiveHub(sc, tap, 20.0, lag_s=2.0)
    assert hub.play_t(0.05) is None                      # nothing yet
    for k in range(6):
        tap("/twin/state", float(k), {"vehicles": {"0": {"pos": [10.0 * k, 0, 0], "vel": [10, 0, 0], "conforming": True}}})
    tap("/twin/telemetry", 1.0, {})                       # not a live topic: dropped
    hub._drain()
    assert hub.latest == 5.0 and tap.q.empty()
    t = hub.play_t(0.05)
    assert t == pytest.approx(3.0)                       # newest minus the lag
    for _ in range(10):
        assert hub.play_t(0.05) >= t                     # never runs backwards, never ahead of the target
        t = hub.t
    assert hub.t <= 3.0 + 1e-9
    f = sc.frame(hub.t)
    assert f.vehicles[0].pos[0] == pytest.approx(30.0)
