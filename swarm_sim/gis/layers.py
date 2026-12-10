"""Georeferenced layers from a Tier A run.

The simulator works in a local east-north-up frame (metres) about the airspace origin (`swarm_sim.osm.LocalFrame`).
This module puts every output on the map: local metres -> WGS84 lon/lat with the same frame the OSM converter
used (so layers register with OpenStreetMap), then -> the UTM zone of the origin for metric analysis.
Distances measured in UTM differ from the simulator's by < 0.05 % over a 1-2 km extract.

Layers (name: geometry; one row per ...):
  extent       Polygon      the airspace bounds
  buildings    Polygon      building (height_m, kind, height_source)
  no_fly       Polygon      no-fly zone
  roads        LineString   road segment
  hubs / pads  Point        landing hub / landing pad
  flights      LineString   flown mission (2D footprint of the logged track, plus mission and schedule attributes)
  flights_3d   LineString Z the same tracks with altitude above ground as Z
  los_events   Point        loss-of-separation event, at the closest-approach midpoint
  requests     Point        mission request at its target (drop / scene / inspection centroid), flown or rejected
"""
from __future__ import annotations

import json
import warnings
from dataclasses import dataclass
from pathlib import Path

import geopandas as gpd
import numpy as np
import pyproj
import shapely
import yaml
from shapely.geometry import Point, Polygon, box

from ..osm import Airspace, LocalFrame

ROOT = Path(__file__).resolve().parents[2]
TARGET_TAGS = ("drop", "on_scene", "inspect")


def utm_epsg(lat: float, lon: float) -> int:
    zone = int((lon + 180) // 6) + 1
    return (32600 if lat >= 0 else 32700) + zone


@dataclass
class Run:
    path: Path
    name: str
    air: Airspace
    frame: LocalFrame
    crs: str                       # metric CRS (UTM of the origin)
    missions: list                 # missions.json: the flown missions, index = vehicle index
    events: dict                   # events.json: los, intrusions, status
    times: np.ndarray              # (L,) log times
    tracks: np.ndarray             # (L, N, 3) local metres, NaN when not airborne
    metrics: dict
    schedule: dict | None          # schedule.json (scheduler runs only)
    config: dict

    @property
    def log_dt(self) -> float:
        return 1.0 / float(self.metrics["params"]["sim"]["log_hz"])

    def utm(self, x, y):
        """Local metres -> metric CRS (arrays)."""
        lat, lon = self.frame.to_latlon(x, y)
        return self._tf.transform(np.asarray(lon, float), np.asarray(lat, float))

    def __post_init__(self):
        self._tf = pyproj.Transformer.from_crs(4326, self.crs, always_xy=True)


def load_run(path, world=None, config=None) -> Run:
    """Load runs/<name>/ and its world. `world` defaults to data/worlds/<world in metrics.json>; `config` to
    configs/tier_a.yaml (used only to regenerate rejected requests: pass the config the run used)."""
    path = Path(path)
    metrics = json.loads((path / "metrics.json").read_text())
    world = Path(world) if world else ROOT / "data" / "worlds" / metrics["world"]
    air = Airspace.load(world / "airspace.json")
    cfg = yaml.safe_load(Path(config or ROOT / "configs/tier_a.yaml").read_text())
    frame = LocalFrame(air.origin["lat"], air.origin["lon"])
    tr = np.load(path / "tracks.npz")
    sched = path / "schedule.json"
    return Run(path, path.name, air, frame, f"EPSG:{utm_epsg(air.origin['lat'], air.origin['lon'])}",
               json.loads((path / "missions.json").read_text()), json.loads((path / "events.json").read_text()),
               tr["times"], tr["tracks"], metrics, json.loads(sched.read_text()) if sched.exists() else None, cfg)


# ------------------------------------------------------------------ geometry helpers
def _lonlat(frame: LocalFrame, geoms, z: bool = False):
    def f(c):
        lat, lon = frame.to_latlon(c[:, 0], c[:, 1])
        return np.column_stack([lon, lat, c[:, 2:]])
    return list(shapely.transform(np.asarray(geoms, dtype=object), f, include_z=z))


def _gdf(run: Run, rows: list[dict], geoms: list, z: bool = False, columns: list[str] | None = None):
    """GeoDataFrame in the run's metric CRS from local-metre geometries."""
    g = gpd.GeoDataFrame(rows, columns=columns, geometry=_lonlat(run.frame, geoms, z) if geoms else [], crs=4326)
    return g.to_crs(run.crs)


def target_of(m: dict):
    """Target of a mission dict: the drop / scene point, or the centroid of the inspection ring."""
    pts = [(w["x"], w["y"]) for w in m["waypoints"] if w["tag"] in TARGET_TAGS]
    return tuple(np.mean(pts, axis=0)) if pts else None


def target_index(m: dict):
    return next((k for k, w in enumerate(m["waypoints"]) if w["tag"] in TARGET_TAGS), None)


def _nearest_hub(run: Run, x: float, y: float):
    if not run.air.hubs:
        return "", float("nan")
    h = min(run.air.hubs, key=lambda h: np.hypot(h.x - x, h.y - y))
    return h.name, float(np.hypot(h.x - x, h.y - y))


# ------------------------------------------------------------------ the layers
def base_layers(run: Run) -> dict:
    air = run.air
    xmin, ymin, xmax, ymax = air.bounds
    out = {"extent": _gdf(run, [{"name": air.name}], [box(xmin, ymin, xmax, ymax)])}
    out["buildings"] = _gdf(run, [{"osm_id": b.osm_id, "height_m": b.height, "kind": b.kind,
                                   "height_source": b.height_source} for b in air.buildings],
                            [Polygon(b.polygon) for b in air.buildings],
                            columns=["osm_id", "height_m", "kind", "height_source"])
    out["no_fly"] = _gdf(run, [{"osm_id": n.osm_id, "reason": n.reason} for n in air.no_fly],
                         [Polygon(n.polygon) for n in air.no_fly], columns=["osm_id", "reason"])
    out["roads"] = _gdf(run, [{"osm_id": r.osm_id, "kind": r.kind} for r in air.roads],
                        [shapely.LineString(r.line) for r in air.roads], columns=["osm_id", "kind"])
    out["hubs"] = _gdf(run, [{"name": h.name, "pads": h.pads, "elevation_m": h.elevation} for h in air.hubs],
                       [Point(h.x, h.y) for h in air.hubs], columns=["name", "pads", "elevation_m"])
    pads = [(h.name, k, p) for h in air.hubs for k, p in enumerate(h.pad_positions())]
    out["pads"] = _gdf(run, [{"hub": n, "pad": k} for n, k, _ in pads], [Point(p) for _, _, p in pads],
                       columns=["hub", "pad"])
    return out


def flight_layers(run: Run) -> dict:
    """`flights` (2D) and `flights_3d` (Z = altitude above ground) from the logged tracks."""
    status = {s["mission"]: s for s in run.events["status"]}
    rows, g2, g3 = [], [], []
    for i, m in enumerate(run.missions):
        p = run.tracks[:, i, :]
        p = p[~np.isnan(p[:, 0])]
        if len(p) == 0:
            continue
        p = p[np.r_[True, np.any(np.abs(np.diff(p, axis=0)) > 1e-6, axis=1)]]     # drop holds (repeated points)
        if len(p) < 2:
            continue
        s, meta = status[m["id"]], m["meta"]
        bump = meta.get("layer_bump", [0, 0])
        rows.append({"mission": m["id"], "original_id": meta.get("original_id", m["id"]), "kind": m["kind"],
                     "priority": m["priority"], "hub": m["hub"], "cooperative": m["cooperative"],
                     "release_t": m["release_t"], "takeoff_t": s["takeoff_t"], "landed_t": s["landed_t"],
                     "state": s["state"], "schedule_status": meta.get("schedule_status", "unscheduled"),
                     "ground_delay_s": meta.get("ground_delay_s", 0.0), "bump_out": bump[0], "bump_back": bump[1],
                     "max_alt_m": float(p[:, 2].max())})
        g2.append(shapely.LineString(p[:, :2]))
        g3.append(shapely.LineString(p))
    flights = _gdf(run, rows, g2)
    flights["length_m"] = flights.length if len(flights) else []
    f3 = _gdf(run, rows, g3, z=True)
    return {"flights": flights, "flights_3d": f3}


def los_layer(run: Run) -> gpd.GeoDataFrame:
    kinds = {m["id"]: m["kind"] for m in run.missions}
    rows, geoms = [], []
    for e in run.events["los"]:
        hub, d = _nearest_hub(run, e["x"], e["y"])
        rows.append({"mission_a": e["a"], "mission_b": e["b"], "kind_a": kinds.get(e["a"], ""),
                     "kind_b": kinds.get(e["b"], ""), "t_start": e["t_start"], "t_end": e["t_end"],
                     "duration_s": round(e["t_end"] - e["t_start"], 2), "min_dist_m": e["min_dist_m"],
                     "z_m": e["z"], "terminal": e["terminal"], "intruder": e["intruder"],
                     "nearest_hub": hub, "hub_dist_m": d})
        geoms.append(Point(e["x"], e["y"]))
    return _gdf(run, rows, geoms, columns=["mission_a", "mission_b", "kind_a", "kind_b", "t_start", "t_end",
                                           "duration_s", "min_dist_m", "z_m", "terminal", "intruder",
                                           "nearest_hub", "hub_dist_m"])


def rejected_missions(run: Run) -> list:
    """Requests the scheduler rejected. They are not flown, so missions.json has none of them: regenerate the
    request stream (deterministic for the seed) and keep the rejected ids, after checking that every decision
    matches its regenerated request (kind and release time). Needs the config the run used."""
    if not run.schedule:
        return []
    rejected = [d for d in run.schedule["decisions"] if d["status"] == "rejected"]
    if not rejected:
        return []
    from ..missions import RoutingParams, generate_missions
    rates = dict(run.metrics["rates_per_h"])
    rates.pop("intruder", None)
    gen = generate_missions(run.air, rates, run.metrics["params"]["sim"]["duration_s"], run.metrics["seed"],
                            RoutingParams(**(run.config.get("routing") or {})))
    by_id = {m.id: m for m in gen}
    out = []
    for d in rejected:
        m = by_id.get(d["mission"])
        if m is None or m.kind != d["kind"] or abs(m.release_t - d["requested_t"]) > 1e-6:
            warnings.warn(f"{run.name}: regenerated requests do not match schedule.json (wrong --config?); "
                          "rejected requests are left out of the requests layer")
            return []
        out.append(m.to_json())
    return out


def requests_layer(run: Run) -> gpd.GeoDataFrame:
    """Every request at its target: flown ones with their schedule outcome, rejected ones regenerated."""
    rows, geoms = [], []
    for m in run.missions:
        t = target_of(m)
        if t is None:
            continue                                                  # intruders have no target
        meta = m["meta"]
        rows.append({"request": meta.get("original_id", m["id"]), "mission": m["id"], "kind": m["kind"],
                     "hub": m["hub"], "requested_t": meta.get("requested_t", m["release_t"]),
                     "status": meta.get("schedule_status", "unscheduled"),
                     "ground_delay_s": meta.get("ground_delay_s", 0.0)})
        geoms.append(Point(t))
    for m in rejected_missions(run):
        rows.append({"request": m["id"], "mission": -1, "kind": m["kind"], "hub": m["hub"],
                     "requested_t": m["release_t"], "status": "rejected", "ground_delay_s": np.nan})
        geoms.append(Point(target_of(m)))
    return _gdf(run, rows, geoms, columns=["request", "mission", "kind", "hub", "requested_t", "status",
                                           "ground_delay_s"])


def build_layers(run: Run) -> dict:
    out = base_layers(run)
    out |= flight_layers(run)
    out["los_events"] = los_layer(run)
    out["requests"] = requests_layer(run)
    return out


def flight_samples(run: Run, min_alt_m: float = 0.5):
    """Airborne log samples as arrays in the metric CRS: (mission index, time, X, Y, altitude)."""
    k, i = np.nonzero(~np.isnan(run.tracks[:, :, 0]) & (np.nan_to_num(run.tracks[:, :, 2], nan=-1) > min_alt_m))
    x, y = run.utm(run.tracks[k, i, 0], run.tracks[k, i, 1])
    return i, run.times[k], np.asarray(x), np.asarray(y), run.tracks[k, i, 2]
