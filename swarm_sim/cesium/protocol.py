"""JSON messages from the server to the CesiumJS page. Positions are the sim's local frame (x east, y north,
z up above the ground at the world origin, metres); the page places them with an east-north-up frame at the
origin, so no projection happens here.

hello  once per connection: world name, origin lat/lon, hubs, no-fly volumes, time span, mode
buildings  once, right after hello: the sim's OSM footprints with base and top heights (the Godot viewer draws
       them; the page ignores the message and uses Cesium OSM Buildings)
frame  every tick: t and per vehicle {id, p, v, yaw, ok, lean?}; optionally predictions; events since the last frame
boxes  about once a second: the intent boxes in force (lo corner, size, certified, phase)
events  replay only, once after buildings: every event of the run and its loss-of-separation list (sim plants), so a
       viewer can draw them on a timeline and jump to them (the Godot viewer does; the page ignores the message)
"""
from __future__ import annotations

import json
import math

import numpy as np

from ..osm import Airspace
from ..viz.scene import Frame, IntentView

MAX_BOXES = 400
MAX_BUILDINGS = 20000
MAX_EVENTS = 5000
MIN_YAW_SPEED_MS = 0.5


def _r(a, n=2):
    return [round(float(x), n) for x in a]


def hello(air: Airspace, span: tuple[float, float], mode: str, fps: float) -> dict:
    return {
        "type": "hello", "world": air.name, "origin": {"lat": air.origin["lat"], "lon": air.origin["lon"]},
        "ceiling_m": air.ceiling_m, "bounds_m": [float(x) for x in air.bounds], "mode": mode, "fps": fps, "span": [round(span[0], 2), round(span[1], 2)],
        "hubs": [{"name": h.name, "x": h.x, "y": h.y, "z": h.elevation, "pads": [list(p) for p in h.pad_positions()]}
                 for h in air.hubs],
        "no_fly": [{"id": n.osm_id, "polygon": [list(p) for p in n.polygon[:-1]], "floor": n.floor,
                    "ceiling": min(n.ceiling, air.ceiling_m), "reason": n.reason} for n in air.no_fly],
    }


def buildings_msg(air: Airspace) -> dict:
    """Footprints in the local frame (open rings, x east / y north, m) with base and top above the ground, as the
    sim's clearance checks use them. `src` says where the height came from (tag, levels or a per-type default)."""
    return {"type": "buildings",
            "b": [{"id": b.osm_id, "ring": [_r(p, 1) for p in b.polygon[:-1]], "base": round(float(b.min_height), 1),
                   "top": round(float(b.height), 1), "src": b.height_source} for b in air.buildings[:MAX_BUILDINGS]]}


def yaw_of(vel) -> float | None:
    """Heading as a math angle (radians, east = 0, counter-clockwise) from the horizontal velocity; None if slow."""
    vx, vy = float(vel[0]), float(vel[1])
    return math.atan2(vy, vx) if math.hypot(vx, vy) >= MIN_YAW_SPEED_MS else None


def frame_msg(f: Frame, predictions: bool = True) -> dict:
    """Truth where the plant gives it (PX4, Tier A), the twin's estimate otherwise."""
    veh = []
    for vid, v in sorted(f.vehicles.items()):
        pos = f.truth.get(vid, v.pos)
        yaw = yaw_of(v.vel)
        veh.append({"id": vid, "p": _r(pos), "v": _r(v.vel), "yaw": None if yaw is None else round(yaw, 3),
                    "ok": bool(v.conforming)})
        if vid in f.lean:
            n = float(np.linalg.norm(f.lean[vid]))
            if n > 1e-6:
                veh[-1]["lean"] = _r(f.lean[vid] / n, 3)
    for vid, pos in sorted(f.truth.items()):            # truth without an estimate yet (first seconds)
        if vid not in f.vehicles:
            veh.append({"id": vid, "p": _r(pos), "v": [0, 0, 0], "yaw": None, "ok": True})
    msg: dict = {"type": "frame", "t": round(f.t, 3), "veh": veh,
                 "ev": [{"t": round(e.t, 2), "kind": e.kind, "text": e.text, "warn": bool(e.warn)} for e in f.events]}
    if predictions and f.predicted:
        msg["pred"] = {f"{h:g}": {str(v): _r(p) for v, p in d.items()} for h, d in f.predicted.items()}
    return msg


def boxes_msg(t: float, intents: list[IntentView], certified_only: bool = False) -> dict:
    sel = [b for b in intents if b.certified or not certified_only][:MAX_BOXES]
    return {"type": "boxes", "t": round(t, 2),
            "b": [{"vid": b.vid, "lo": _r(b.lo), "size": _r(b.size), "cert": bool(b.certified), "phase": b.phase}
                  for b in sel]}


def events_msg(events: list, los: list | None = None) -> dict:
    """Every event of a replayed run (t, kind, text, warn), and its loss-of-separation events from the plant's
    truth (`events.json` of a sim-plant run: pair, start, end, closest distance, terminal or en-route), both sorted
    by time and capped at MAX_EVENTS."""
    ev = sorted(events, key=lambda e: e.t)[:MAX_EVENTS]
    ls = sorted(los or [], key=lambda e: float(e["t_start"]))[:MAX_EVENTS]
    return {"type": "events",
            "ev": [{"t": round(e.t, 2), "kind": e.kind, "text": e.text, "warn": bool(e.warn)} for e in ev],
            "los": [{"t0": round(float(e["t_start"]), 2), "t1": round(float(e.get("t_end", e["t_start"])), 2),
                     "a": int(e["a"]), "b": int(e["b"]), "d": round(float(e.get("min_dist_m", 0.0)), 1),
                     "terminal": bool(e.get("terminal", False))} for e in ls]}


def layers_msg(layers: dict) -> dict:
    """A GIS layer set (swarm_sim.cesium.gislayers.load_layers), sent once after hello in replay mode."""
    return {"type": "layers", **layers}


def dumps(msg: dict) -> str:
    return json.dumps(msg, separators=(",", ":"), default=float)


def parse_command(text: str) -> dict | None:
    """Client -> server: {"cmd": "play"|"pause"|"seek"|"speed", "t": s, "speed": x}. None if it is not one."""
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(d, dict) or d.get("cmd") not in ("play", "pause", "seek", "speed", "restart"):
        return None
    out: dict = {"cmd": d["cmd"]}
    for k in ("t", "speed"):
        if k in d:
            try:
                v = float(d[k])
            except (TypeError, ValueError):
                return None
            if not math.isfinite(v):
                return None
            out[k] = v
    return out


def clamp_speed(x: float) -> float:
    return float(np.clip(x, 0.1, 32.0))
