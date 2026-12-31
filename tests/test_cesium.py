"""CesiumJS viewer: JSON protocol, per-client playback, the WebSocket server (replay and live), the page config."""
import asyncio
import json
import math
import sys
import urllib.error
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


def test_buildings_message(air):
    m = protocol.buildings_msg(air)
    assert m["type"] == "buildings" and len(m["b"]) == len(air.buildings) > 0
    b, src = m["b"][0], air.buildings[0]
    assert b["id"] == src.osm_id and len(b["ring"]) == len(src.polygon) - 1          # sent open
    assert b["ring"][0] == pytest.approx(src.polygon[0], abs=0.06) and b["top"] >= b["base"] >= 0.0
    json.loads(protocol.dumps(m))


def test_slow_vehicle_has_no_yaw():
    assert protocol.yaw_of([0.1, 0.2, 5.0]) is None
    assert protocol.yaw_of([0.0, 3.0, 0.0]) == pytest.approx(math.pi / 2)


def test_boxes_message_caps_and_filters():
    iv = [IntentView(i % 3, np.zeros(3), np.ones(3), i % 2 == 0, "en_route", "admitted") for i in range(600)]
    m = protocol.boxes_msg(1.0, iv)
    assert len(m["b"]) == protocol.MAX_BOXES
    assert all(b["cert"] for b in protocol.boxes_msg(1.0, iv, certified_only=True)["b"])


def test_events_message_sorted_and_capped(air, monkeypatch):
    sc = make_scene(air)
    sc.feed("/twin/replan", 2.0, {"vid": 0, "status": "contingent", "hover_s": 4})
    los = [{"a": 2, "b": 1, "t_start": 7.0, "t_end": 9.5, "min_dist_m": 14.04, "terminal": False, "x": 1.0},
           {"a": 0, "b": 1, "t_start": 4.0, "min_dist_m": 20.0, "terminal": True}]
    m = protocol.events_msg(sc.events, los)
    assert m["type"] == "events"
    assert [(e["t"], e["kind"], e["warn"]) for e in m["ev"]] == [(2.0, "replan", True), (5.0, "alert", False)]
    assert m["los"] == [{"t0": 4.0, "t1": 4.0, "a": 0, "b": 1, "d": 20.0, "terminal": True},
                        {"t0": 7.0, "t1": 9.5, "a": 2, "b": 1, "d": 14.0, "terminal": False}]
    assert protocol.events_msg([], None) == {"type": "events", "ev": [], "los": []}
    monkeypatch.setattr(protocol, "MAX_EVENTS", 1)
    m = protocol.events_msg(sc.events, los)
    assert len(m["ev"]) == 1 and m["ev"][0]["t"] == 2.0 and len(m["los"]) == 1 and m["los"][0]["t0"] == 4.0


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


def test_playback_lead_in_starts_early_and_shows_the_pad(air):
    sc = make_scene(air)                                  # the drone's data starts at t = 0
    pb = Playback(sc, t_start=0.0)
    assert pb.t0 == 0.0 and not pb.preroll
    sc2 = Scene(air)                                      # data starts at t = 20 s
    for k in range(5):
        sc2.feed("/twin/state", 20.0 + k, {"vehicles": {"0": {"pos": [5.0 * k, 1.0, 2.0], "vel": [5, 0, 0],
                                                            "conforming": True}}})
    assert Playback(sc2).t0 == 20.0                       # default: first logged sample
    pb = Playback(sc2, t_start=0.0)
    assert pb.t0 == 0.0 and pb.t == 0.0 and pb.preroll
    f = pb.frame()                                        # before its data: drawn at its first position, at rest
    assert list(f.vehicles) == [0] and tuple(f.vehicles[0].pos) == (0.0, 1.0, 2.0) and not f.vehicles[0].vel.any()
    pb.command({"cmd": "seek", "t": 22.0})
    assert pb.frame().vehicles[0].pos[0] == pytest.approx(10.0)       # real data takes over
    pb.command({"cmd": "restart"})
    assert pb.t == 0.0
    assert Playback(sc2, t_start=-5.0).t0 == 0.0 and Playback(sc2, t_start=999.0).t0 == pb.t1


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
            second = json.loads(await asyncio.wait_for(ws.recv(), 5))
            assert second["type"] == "buildings" and len(second["b"]) == len(air.buildings)
            third = json.loads(await asyncio.wait_for(ws.recv(), 5))
            assert third["type"] == "events" and [e["kind"] for e in third["ev"]] == ["alert"] and third["los"] == []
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


# ------------------------------------------------------------------ recording endpoints
def _post(port, path, body=b"{}", key="k"):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=body, method="POST",
                                 headers={"X-Rec-Key": key, "Content-Type": "application/octet-stream"})
    try:
        with urllib.request.urlopen(req) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_recording_endpoints(tmp_path, monkeypatch):
    monkeypatch.setattr("swarm_sim.cesium.server.encode_video", lambda d, fps, out: None)
    srv = start_page_server("127.0.0.1", 0, 9000, tmp_path)
    try:
        port = srv.server_address[1]
        key = json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/config.json").read())["recKey"]
        assert key and json.loads(urllib.request.urlopen(f"http://127.0.0.1:{port}/config.json").read())["recording"]
        assert _post(port, "/rec/start", key="wrong")[0] == 403            # no key, no write
        code, s = _post(port, "/rec/start", key=key)
        assert code == 200 and (tmp_path / s["session"]).is_dir()
        png = b"\x89PNG\r\n\x1a\nxxxx"
        assert _post(port, f"/rec/frame?s={s['session']}&n=7", png, key)[0] == 200
        assert (tmp_path / s["session"] / "frame_00007.png").read_bytes() == png
        assert _post(port, f"/rec/frame?s={s['session']}&n=8", b"\xff\xd8\xff\xe0jpeg", key)[0] == 200
        assert (tmp_path / s["session"] / "frame_00008.jpg").exists()
        assert _post(port, f"/rec/frame?s={s['session']}&n=7", b"not a png", key)[0] == 400
        assert _post(port, f"/rec/frame?s={s['session']}&n=../x", png, key)[0] == 400
        assert _post(port, "/rec/frame?s=../../evil&n=1", png, key)[0] == 400
        code, f = _post(port, f"/rec/finish?s={s['session']}&fps=15", b"", key)
        assert code == 200 and f["frames"] == 2 and f["mp4"] is None and "frames are kept" in f["note"]
    finally:
        srv.shutdown()
    srv2 = start_page_server("127.0.0.1", 0, 9000)                          # no rec_dir: recording off
    try:
        p2 = srv2.server_address[1]
        assert not json.loads(urllib.request.urlopen(f"http://127.0.0.1:{p2}/config.json").read())["recording"]
        assert _post(p2, "/rec/start", key="")[0] == 403
    finally:
        srv2.shutdown()


def test_seek_makes_boxes_due_again(air):
    pb = Playback(make_scene(air))
    assert not pb.dirty
    pb.command({"cmd": "seek", "t": 3.0})
    assert pb.dirty and pb.last_t == 3.0
    pb.dirty = False
    pb.command({"cmd": "restart"})
    assert pb.dirty and pb.t == pb.t0


# ------------------------------------------------------------------ GIS layers
def test_gis_layers_roundtrip(air, tmp_path):
    gpd = pytest.importorskip("geopandas")
    pytest.importorskip("pyproj")
    from pyproj import Transformer
    from shapely.geometry import Point, Polygon

    from swarm_sim.cesium.gislayers import load_layers
    from swarm_sim.osm import LocalFrame

    fr = LocalFrame(air.origin["lat"], air.origin["lon"])
    zone = int((air.origin["lon"] + 180) // 6) + 1
    crs = f"EPSG:326{zone:02d}"
    to_utm = Transformer.from_crs(4326, crs, always_xy=True)

    def utm(x, y):
        lat, lon = fr.to_latlon(x, y)
        return to_utm.transform(float(lon), float(lat))

    def poly(x, y, s):
        return Polygon([utm(x, y), utm(x + s, y), utm(x + s, y + s), utm(x, y + s)])

    gpkg = tmp_path / "run.gpkg"
    kw = {"driver": "GPKG"}
    gpd.GeoDataFrame({"mission_a": [0], "mission_b": [1], "kind_a": ["delivery"], "kind_b": ["emergency"],
                      "t_start": [10.0], "t_end": [12.0], "min_dist_m": [20.0], "z_m": [31.5], "terminal": [False],
                      "nearest_hub": ["west_depot"]}, geometry=[Point(utm(100, 50))], crs=crs).to_file(gpkg, layer="los_events", **kw)
    gpd.GeoDataFrame({"los_all": [3.0], "los_enroute": [1.0], "los_terminal": [2.0], "traffic_s": [9.0], "delay_idw_s": [5.0],
                      "los_all_class": ["hot99"], "los_enroute_class": ["ns"], "los_terminal_class": ["ns"],
                      "traffic_s_class": ["ns"]}, geometry=[poly(0, 0, 50)], crs=crs).to_file(gpkg, layer="grid", **kw)
    gpd.GeoDataFrame({"osm_id": [5, 6], "height_m": [12.0, 8.0], "overflights": [4, 0], "ovf_delivery": [3, 0],
                      "ovf_emergency": [1, 0], "ovf_inspection": [0, 0]},
                     geometry=[poly(10, 10, 20), poly(60, 60, 10)], crs=crs).to_file(gpkg, layer="buildings", **kw)
    gpd.GeoDataFrame({"lateral_m": [20.0]}, geometry=[poly(-20, -20, 200)], crs=crs).to_file(gpkg, layer="corridor", **kw)
    gpd.GeoDataFrame({"hub": ["west_depot"], "radius_m": [40.0]}, geometry=[poly(-40, -40, 80)], crs=crs).to_file(
        gpkg, layer="hub_buffers", **kw)

    L = load_layers(gpkg, air)
    assert L["name"] == "run" and L["counts"] == {"los": 1, "los_terminal": 0, "cells": 1, "buildings_overflown": 1}
    ev = L["los"][0]
    assert ev["p"] == pytest.approx([100.0, 50.0, 31.5], abs=0.05) and ev["terminal"] is False and ev["b"] == "emergency"
    assert L["cells"][0]["los_all_class"] == "hot99" and len(L["cells"][0]["ring"]) == 4
    assert np.array(L["cells"][0]["ring"]).min(axis=0) == pytest.approx([0, 0], abs=0.1)
    b = L["buildings"][0]
    assert b["id"] == 5 and b["n"] == 4 and b["by"] == [3, 1, 0] and b["h"] == 12.0      # the unflown one is left out
    assert len(L["corridor"]) == 1 and L["rings"][0]["radius"] == 40.0
    json.loads(protocol.dumps(protocol.layers_msg(L)))
