"""Spatial analysis of a Tier A run. Every function takes layers from `swarm_sim.gis.layers` (metric CRS).

Mapped to the methods in GIS 135 (Spatial Analysis with GIS):
  spatial queries           hub_distance_stats, the terminal / en-route split of loss-of-separation events
  buffering                 hub_buffer_table, corridor_footprint
  overlay                   building_exposure, zone_exposure, service_areas, grid_metrics (building cover)
  interpolation             idw
  network analysis          road_vs_drone
  surface analysis          building_clearance (obstacle surface = building heights)
  spatial autocorrelation   hotspots (global Moran's I, local Getis-Ord Gi*)
"""
from __future__ import annotations

from dataclasses import dataclass

import geopandas as gpd
import networkx as nx
import numpy as np
import pandas as pd
import shapely
from esda.getisord import G_Local
from esda.moran import Moran
from libpysal.weights import Queen
from scipy.spatial import cKDTree
from scipy.stats import norm, spearmanr
from shapely.geometry import LineString, MultiPoint, Point

from ..missions import RoutingParams
from .layers import Run, flight_samples, target_index, target_of

# Study defaults (report them with results; all are command-line options of scripts/gis_workflow.py)
CELL_M: float = 50.0                                  # fishnet cell
EXPOSURE_M: float = 50.0                              # building exposure distance
ROAD_SPEED_KMH: float = 30.0                          # free-flow road speed
BUFFER_RADII_M: tuple[float, ...] = (40.0, 100.0, 250.0)   # 40 m = the simulator's terminal radius
CLEARANCE_MIN_ALT_M: float = 15.0
CLEARANCE_RADIUS_M: float = 5.0


# ------------------------------------------------------------------ grid (fishnet)
@dataclass
class Grid:
    gdf: gpd.GeoDataFrame
    xmin: float
    ymin: float
    cell: float
    nx: int
    ny: int

    def index(self, x, y) -> np.ndarray:
        """Cell index of each point (ix * ny + iy), -1 outside the grid."""
        ix = np.floor((np.asarray(x, float) - self.xmin) / self.cell).astype(int)
        iy = np.floor((np.asarray(y, float) - self.ymin) / self.cell).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return np.where(ok, ix * self.ny + iy, -1)

    def count(self, x, y, weights=None) -> np.ndarray:
        idx = self.index(x, y)
        keep = idx >= 0
        return np.bincount(idx[keep], weights=None if weights is None else np.asarray(weights)[keep],
                           minlength=self.nx * self.ny).astype(float)


def fishnet(extent: gpd.GeoDataFrame, cell_m: float) -> Grid:
    xmin, ymin, xmax, ymax = extent.total_bounds
    nx_, ny_ = int(np.ceil((xmax - xmin) / cell_m)), int(np.ceil((ymax - ymin) / cell_m))
    gx, gy = np.meshgrid(np.arange(nx_), np.arange(ny_), indexing="ij")
    ix, iy = gx.ravel(), gy.ravel()
    cells = shapely.box(xmin + ix * cell_m, ymin + iy * cell_m, xmin + (ix + 1) * cell_m, ymin + (iy + 1) * cell_m)
    gdf = gpd.GeoDataFrame({"cell": np.arange(len(ix)), "ix": ix, "iy": iy}, geometry=cells, crs=extent.crs)
    return Grid(gdf, xmin, ymin, cell_m, nx_, ny_)


def grid_metrics(grid: Grid, run: Run, layers: dict) -> gpd.GeoDataFrame:
    """Per-cell counts and surfaces. los_*: loss-of-separation events; traffic_s: airborne flight-seconds;
    req_n / rej_n / delay_s: requests, rejections and mean ground delay by target cell; bld_cover and bld_h_max:
    building cover fraction and tallest building (the obstacle surface)."""
    g = grid.gdf.copy()
    los, req = layers["los_events"], layers["requests"]
    lx, ly = los.geometry.x.to_numpy(), los.geometry.y.to_numpy()
    term = los["terminal"].to_numpy(bool)
    g["los_all"] = grid.count(lx, ly)
    g["los_enroute"] = grid.count(lx[~term], ly[~term])
    g["los_terminal"] = grid.count(lx[term], ly[term])
    _, _, sx, sy, _ = flight_samples(run)
    g["traffic_s"] = grid.count(sx, sy) * run.log_dt
    rx, ry = req.geometry.x.to_numpy(), req.geometry.y.to_numpy()
    rej = (req["status"] == "rejected").to_numpy()
    g["req_n"] = grid.count(rx, ry)
    g["rej_n"] = grid.count(rx[rej], ry[rej])
    d = req["ground_delay_s"].to_numpy(float)
    ok = ~np.isnan(d)
    n_ok = grid.count(rx[ok], ry[ok])
    g["delay_s"] = np.divide(grid.count(rx[ok], ry[ok], d[ok]), n_ok, out=np.zeros_like(n_ok), where=n_ok > 0)
    b = layers["buildings"][["height_m", "geometry"]]
    inter = gpd.overlay(g[["cell", "geometry"]], b, how="intersection", keep_geom_type=True)
    inter["a"] = inter.area
    cover = inter.groupby("cell")["a"].sum()
    g["bld_cover"] = (g["cell"].map(cover).fillna(0.0) / grid.cell ** 2).clip(0, 1)
    g["bld_h_max"] = g["cell"].map(inter.groupby("cell")["height_m"].max()).fillna(0.0)
    return g


# ------------------------------------------------------------------ spatial autocorrelation
def _bh(p: np.ndarray) -> np.ndarray:
    """Benjamini-Hochberg false-discovery-rate adjusted p-values."""
    n = len(p)
    order = np.argsort(p)
    adj = np.minimum.accumulate((p[order] * n / np.arange(1, n + 1))[::-1])[::-1]
    out = np.empty(n)
    out[order] = np.minimum(adj, 1.0)
    return out


def hotspots(grid: gpd.GeoDataFrame, col: str, permutations: int = 999, seed: int = 1) -> tuple[gpd.GeoDataFrame, dict]:
    """Global Moran's I (permutation test) and local Getis-Ord Gi* of `col` on queen-contiguity weights.

    Adds `<col>_gi_z` (Gi* z-score), `<col>_gi_q` (two-sided p from the z-score, Benjamini-Hochberg adjusted across all
    cells, as ArcGIS Hot Spot Analysis does) and `<col>_class`: hot99 / hot95 / ns / cold95 / cold99 at q < 0.01 / 0.05.
    The permutation p-values of Gi* are deliberately not used: when events fall in only a handful of cells they are
    degenerate (empty cells come out "significant"). A constant column (for example no events at all) has no spatial
    pattern: all `ns`, statistics NaN. Read the hot spots; `cold` cells of a sparse count mostly mean "nothing
    happened here", so the summary does not count them."""
    g = grid.copy()
    y = g[col].to_numpy(float)
    if np.ptp(y) == 0:
        g[f"{col}_gi_z"], g[f"{col}_gi_q"], g[f"{col}_class"] = 0.0, 1.0, "ns"
        return g, {"column": col, "moran_I": float("nan"), "moran_p": float("nan"), "moran_z": float("nan"),
                   "hot_cells": 0}
    # separate weights objects: Moran row-standardizes its weights in place, and Gi* wants binary weights
    # with the cell itself included (star=True adds the diagonal)
    np.random.seed(seed)
    mi = Moran(y, Queen.from_dataframe(g, use_index=False, silence_warnings=True), permutations=permutations)
    gi = G_Local(y, Queen.from_dataframe(g, use_index=False, silence_warnings=True), transform="B", star=True,
                 permutations=0, n_jobs=1, alternative="two-sided")
    z = np.asarray(gi.Zs)
    q = _bh(2 * norm.sf(np.abs(z)))
    cls = np.full(len(g), "ns", dtype=object)
    cls[(z > 0) & (q < 0.05)] = "hot95"
    cls[(z > 0) & (q < 0.01)] = "hot99"
    cls[(z < 0) & (q < 0.05)] = "cold95"
    cls[(z < 0) & (q < 0.01)] = "cold99"
    g[f"{col}_gi_z"], g[f"{col}_gi_q"], g[f"{col}_class"] = z, q, cls
    return g, {"column": col, "moran_I": float(mi.I), "moran_expected": float(mi.EI), "moran_p": float(mi.p_sim),
               "moran_z": float(mi.z_sim), "hot_cells": int(np.isin(cls, ["hot95", "hot99"]).sum()),
               "cells_with_values": int((y > 0).sum())}


def clustering_verdict(st: dict) -> str:
    """Plain-language reading of a global Moran result. Significant clustering needs |z| > 1.96; the permutation
    p-value is not used because it is unreliable when the values sit in a handful of cells."""
    z = st.get("moran_z")
    if z is None or z != z:
        return "no pattern (constant)"
    return "clustered" if z > 1.96 else "dispersed" if z < -1.96 else "no significant clustering"


# ------------------------------------------------------------------ interpolation
def idw(points: gpd.GeoDataFrame, col: str, targets: gpd.GeoSeries, power: float = 2.0, k: int = 8) -> np.ndarray:
    """Inverse-distance-weighted estimate of `col` (k nearest points) at the target locations."""
    p = points[points[col].notna()]
    if len(p) == 0:
        return np.full(len(targets), np.nan)
    xy = np.column_stack([p.geometry.x, p.geometry.y])
    d, i = cKDTree(xy).query(np.column_stack([targets.x, targets.y]), k=min(k, len(p)))
    d, i = np.atleast_2d(d.T).T, np.atleast_2d(i.T).T
    w = 1.0 / np.maximum(d, 1e-6) ** power
    return (w * p[col].to_numpy(float)[i]).sum(axis=1) / w.sum(axis=1)


# ------------------------------------------------------------------ buffering
def hub_buffer_table(layers: dict, radii=BUFFER_RADII_M) -> tuple[list, gpd.GeoDataFrame]:
    """Loss-of-separation events and flights inside concentric buffers of each hub. Returns the table rows and a
    polygon layer of the buffers."""
    hubs, los, fl = layers["hubs"], layers["los_events"], layers["flights"]
    rows, polys = [], []
    for r in radii:
        buf = gpd.GeoDataFrame({"hub": hubs["name"], "radius_m": r}, geometry=hubs.buffer(r), crs=hubs.crs)
        polys.append(buf)
        lj = gpd.sjoin(los, buf, predicate="within", how="inner")
        fj = gpd.sjoin(fl[["mission", "geometry"]], buf, predicate="intersects", how="inner")
        for h in hubs["name"]:
            rows.append({"hub": h, "radius_m": r, "los_events": int((lj["hub"] == h).sum()),
                         "los_share": float((lj["hub"] == h).sum() / max(len(los), 1)),
                         "flights_inside": int(fj.loc[fj["hub"] == h, "mission"].nunique())})
    return rows, gpd.GeoDataFrame(pd.concat(polys, ignore_index=True), crs=hubs.crs)


def corridor_footprint(layers: dict, lateral_m: float) -> dict:
    """Union of flight tracks buffered by the intent lateral buffer: how much of the airspace plan the
    traffic occupies, and how many buildings lie under it."""
    fl, b, ext = layers["flights"], layers["buildings"], layers["extent"]
    if len(fl) == 0:
        return {"lateral_m": lateral_m, "area_km2": 0.0, "share_of_extent": 0.0, "buildings_under": 0}
    # tracks are logged at 2 Hz, so straight legs carry hundreds of collinear vertices: simplify (1 m, far below the
    # corridor width) before buffering, or the union of overlapping buffers takes minutes
    foot = shapely.union_all(fl.geometry.simplify(1.0).buffer(lateral_m, quad_segs=8).to_numpy())
    gdf = gpd.GeoDataFrame({"lateral_m": [lateral_m]}, geometry=[foot], crs=fl.crs)
    under = int(b.intersects(foot).sum())
    return {"lateral_m": lateral_m, "area_km2": float(foot.area / 1e6),
            "share_of_extent": float(foot.area / ext.area.iloc[0]), "buildings_under": under, "geometry": gdf}


# ------------------------------------------------------------------ overlay
def building_exposure(layers: dict, exposure_m: float) -> gpd.GeoDataFrame:
    """Buildings with the number of distinct flights whose track passes within `exposure_m` of the footprint
    (`overflights`, and per mission kind). A horizontal proxy for noise and privacy exposure: it ignores altitude."""
    b, fl = layers["buildings"].copy(), layers["flights"]
    b["overflights"] = 0
    for k in ("delivery", "emergency", "inspection"):
        b[f"ovf_{k}"] = 0
    if len(fl):
        j = gpd.sjoin(b[["osm_id", "geometry"]], fl[["mission", "kind", "geometry"]], predicate="dwithin",
                      distance=exposure_m, how="inner")
        b["overflights"] = b["osm_id"].map(j.groupby("osm_id")["mission"].nunique()).fillna(0).astype(int)
        for k in ("delivery", "emergency", "inspection"):
            b[f"ovf_{k}"] = b["osm_id"].map(j[j["kind"] == k].groupby("osm_id")["mission"].nunique()).fillna(0).astype(int)
    return b


def service_areas(layers: dict) -> gpd.GeoDataFrame:
    """Thiessen (Voronoi) polygons of the hubs clipped to the extent: the area closest to each hub."""
    hubs, ext = layers["hubs"], layers["extent"].geometry.iloc[0]
    if len(hubs) < 2:
        return gpd.GeoDataFrame({"zone": hubs["name"]}, geometry=[ext] * len(hubs), crs=hubs.crs)
    vor = shapely.voronoi_polygons(MultiPoint(hubs.geometry.tolist()), extend_to=ext)
    rows = []
    for cell in vor.geoms:
        name = next(n for n, p in zip(hubs["name"], hubs.geometry) if cell.contains(p))
        rows.append({"zone": name, "geometry": cell.intersection(ext)})
    return gpd.GeoDataFrame(rows, geometry="geometry", crs=hubs.crs)


def zone_exposure(layers: dict, zones: gpd.GeoDataFrame) -> tuple[gpd.GeoDataFrame, list]:
    """Flight kilometres, distinct flights, requests and rejections per zone, and (when the zones carry numeric
    attributes, for example Census income or population) the Spearman correlation of traffic density with each.
    `zones` needs a `zone` column; it is reprojected to the layers' CRS."""
    fl, req = layers["flights"], layers["requests"]
    z = zones.to_crs(fl.crs).reset_index(drop=True).copy()
    z["area_km2"] = z.area / 1e6
    z["flight_km"], z["flights_n"], z["req_n"], z["rej_n"] = 0.0, 0, 0, 0
    if len(fl):
        lines = gpd.GeoDataFrame(fl[["mission"]], geometry=fl.geometry.simplify(0.5), crs=fl.crs)   # see corridor_footprint
        ov = gpd.overlay(lines, z[["zone", "geometry"]], how="intersection", keep_geom_type=True)
        ov["km"] = ov.length / 1000.0
        z["flight_km"] = z["zone"].map(ov.groupby("zone")["km"].sum()).fillna(0.0)
        z["flights_n"] = z["zone"].map(ov.groupby("zone")["mission"].nunique()).fillna(0).astype(int)
    rj = gpd.sjoin(req[["status", "ground_delay_s", "geometry"]], z[["zone", "geometry"]], predicate="within", how="inner")
    z["req_n"] = z["zone"].map(rj.groupby("zone").size()).fillna(0).astype(int)
    z["rej_n"] = z["zone"].map(rj[rj["status"] == "rejected"].groupby("zone").size()).fillna(0).astype(int)
    acc = rj[rj["status"] != "rejected"]
    z["delay_mean_s"] = z["zone"].map(acc.groupby("zone")["ground_delay_s"].mean())
    z["delayed_share"] = z["zone"].map((acc["ground_delay_s"] > 0).groupby(acc["zone"]).mean())
    z["km_per_km2"] = z["flight_km"] / z["area_km2"]
    z["rej_rate"] = np.divide(z["rej_n"], z["req_n"], out=np.full(len(z), np.nan), where=z["req_n"] > 0)
    corr = []
    if len(z) >= 8:
        for c in z.select_dtypes("number").columns:
            if c in {"area_km2", "flight_km", "flights_n", "req_n", "rej_n", "km_per_km2", "rej_rate", "delay_mean_s", "delayed_share"} or z[c].nunique() < 3:
                continue
            rho, p = spearmanr(z["km_per_km2"], z[c], nan_policy="omit")
            corr.append({"attribute": c, "spearman_rho": float(rho), "p": float(p), "n": len(z)})
    return z, corr


# ------------------------------------------------------------------ network analysis
def _road_graph(roads: gpd.GeoDataFrame, step_m: float = 10.0) -> nx.Graph:
    """Routable graph from road linework: node the lines at their crossings (OSM extracts and the bundled fixture do
    not always share a vertex at a junction), then densify to `step_m` so a point snaps to within ~step/2 of the
    road. Bridges and tunnels are not distinguished: crossing roads are assumed to connect."""
    g = nx.Graph()
    if len(roads) == 0:
        return g
    noded = shapely.segmentize(shapely.union_all(roads.geometry.to_numpy()), step_m)
    for line in getattr(noded, "geoms", [noded]):
        c = np.round(np.asarray(line.coords)[:, :2], 3)
        for a, b in zip(c[:-1], c[1:]):
            ka, kb = tuple(a), tuple(b)
            if ka != kb:
                g.add_edge(ka, kb, weight=float(np.hypot(*(a - b))))
    if g.number_of_nodes():
        g = g.subgraph(max(nx.connected_components(g), key=len)).copy()
    return g


def road_vs_drone(run: Run, layers: dict, speed_kmh: float = ROAD_SPEED_KMH):
    """For each delivered delivery / emergency mission: shortest road route hub -> target (hub and target
    snapped to the nearest road node, the snap distance added) against the simulated drone flight to the target.
    Road time = road length / `speed_kmh` (free-flow, no signals or traffic: an ASSUMPTION, report it)."""
    roads, hubs = layers["roads"], layers["hubs"].set_index("name")
    graph = _road_graph(roads)
    if graph.number_of_nodes() == 0:
        return gpd.GeoDataFrame(), {}
    nodes = list(graph.nodes)
    tree = cKDTree(np.array(nodes))
    status = {s["mission"]: s for s in run.events["status"]}
    fl = layers["flights"].set_index("mission")
    rows, geoms = [], []
    for m in run.missions:
        if m["kind"] not in ("delivery", "emergency") or m["id"] not in fl.index:
            continue
        s, k, t = status[m["id"]], target_index(m), target_of(m)
        if s["state"] != "landed" or k is None or k >= len(s["wp_times"]) or t is None:
            continue
        drone_s = s["wp_times"][k] - m["waypoints"][k]["hold_s"] - s["takeoff_t"]      # take-off -> arrival at the target
        o = hubs.loc[m["hub"], "geometry"]
        tx, ty = run.utm(*t)
        dest = Point(float(tx), float(ty))
        d0, i0 = tree.query([o.x, o.y])
        d1, i1 = tree.query([dest.x, dest.y])
        try:
            path = nx.shortest_path_length(graph, nodes[i0], nodes[i1], weight="weight")
        except nx.NetworkXNoPath:
            continue
        road_m = float(d0 + path + d1)
        road_s = road_m / (speed_kmh / 3.6)
        straight = float(o.distance(dest))
        delay = float(fl.loc[m["id"], "ground_delay_s"])                       # held on the ground by the scheduler
        rows.append({"mission": m["id"], "kind": m["kind"], "hub": m["hub"], "straight_m": straight,
                     "road_m": road_m, "circuity": road_m / straight if straight > 0 else np.nan,
                     "road_s": road_s, "drone_s": float(drone_s), "time_saved_s": road_s - drone_s,
                     "speedup": road_s / drone_s if drone_s > 0 else np.nan,
                     "delay_s": delay, "e2e_s": delay + float(drone_s), "snap_m": float(max(d0, d1))})
        geoms.append(LineString([(o.x, o.y), (dest.x, dest.y)]))
    od = gpd.GeoDataFrame(rows, geometry=geoms, crs=roads.crs)
    if len(od) == 0:
        return od, {}
    summ = {"n": len(od), "speed_kmh": speed_kmh, "median_circuity": float(od["circuity"].median()),
            "median_road_s": float(od["road_s"].median()), "median_drone_s": float(od["drone_s"].median()),
            "median_speedup": float(od["speedup"].median()),
            "drone_faster_share": float((od["time_saved_s"] > 0).mean()),
            "faster_share_by_road_kmh": {str(v): float(((od["road_m"] / (v / 3.6)) > od["drone_s"]).mean())
                                         for v in (10, 20, 30, 50)},
            "median_delay_s": float(od["delay_s"].median()), "median_e2e_s": float(od["e2e_s"].median()),
            "faster_share_e2e_by_road_kmh": {str(v): float(((od["road_m"] / (v / 3.6)) > od["e2e_s"]).mean())
                                             for v in (10, 20, 30, 50)},
            "median_snap_m": float(od["snap_m"].median()), "max_snap_m": float(od["snap_m"].max())}
    return od, summ


# ------------------------------------------------------------------ surface analysis
def building_clearance(run: Run, layers: dict, min_alt_m: float = CLEARANCE_MIN_ALT_M,
                       radius_m: float = CLEARANCE_RADIUS_M) -> tuple[pd.Series, dict]:
    """Minimum height of each flight above the obstacle surface (building tops) within `radius_m`.
    `transit` flights (delivery, emergency) are measured on their cruise legs only: samples within 1 m of the mission's
    lowest cruise altitude. Climbs and descents at pads and drop points are vertical segments that the router checks
    with a separate, smaller radius, and a descent beside a building would otherwise read as low clearance.
    `inspection` flights fly close to their target building by design and are measured on every sample at or above
    `min_alt_m`. Returns per-flight clearance (index = mission id; flights never near a building are absent) and a
    summary by group; only `transit` is held to the routing clearance."""
    b = layers["buildings"]
    i, _, x, y, z = flight_samples(run)
    cruise = np.array([min((w["z"] for w in m["waypoints"] if w["tag"] == "cruise"), default=np.inf)
                       for m in run.missions])
    transit = np.array([m["kind"] in ("delivery", "emergency") for m in run.missions])
    thresh = np.where(transit, np.maximum(min_alt_m, cruise - 1.0), min_alt_m)
    keep = z >= thresh[i]
    i, x, y, z = i[keep], x[keep], y[keep], z[keep]
    tree = shapely.STRtree(b.geometry.to_numpy())
    pi, bi = tree.query(shapely.points(x, y), predicate="dwithin", distance=radius_m)
    clear = z[pi] - b["height_m"].to_numpy()[bi]
    s = pd.DataFrame({"mission": i[pi], "clearance": clear}).groupby("mission")["clearance"].min()
    kind = layers["flights"].set_index("mission")["kind"]
    required = RoutingParams(**(run.config.get("routing") or {})).clearance_m
    summ: dict = {"radius_m": radius_m, "min_alt_m": min_alt_m, "required_m": required}
    for name, kinds in (("transit", ("delivery", "emergency")), ("inspection", ("inspection",))):
        v = s[s.index.map(kind).isin(kinds)]
        summ[name] = {"flights": int(len(v)),
                      "min_m": float(v.min()) if len(v) else float("nan"),
                      "p5_m": float(np.percentile(v, 5)) if len(v) else float("nan"),
                      "median_m": float(v.median()) if len(v) else float("nan"),
                      "below_required": int((v < required).sum())}
    return s, summ
