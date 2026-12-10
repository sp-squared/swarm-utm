"""GIS workflow results (a run's GeoPackage from scripts/gis_workflow.py) as compact JSON for the CesiumJS page.

Everything is converted from the GeoPackage's CRS (UTM) to the sim's local frame (x east, y north, metres about the
world origin), the frame the page already places drones in. Layers:

los        loss-of-separation events: x, y, z (m above ground), terminal, t_start, t_end, min distance, kinds
cells      the 50 m fishnet: 4 corners and los_all / los_enroute / los_terminal, traffic_s, delay_idw_s, Gi* classes
buildings  footprints with sim height and overflight counts (all, by kind)
corridor   the 20 m flown-corridor footprint (rings)
rings      hub buffers: circles as rings (hub, radius)
"""
from __future__ import annotations

from pathlib import Path

from ..osm import Airspace, LocalFrame

CELL_FIELDS = ("los_all", "los_enroute", "los_terminal", "traffic_s", "delay_idw_s")
CLASS_FIELDS = ("los_all_class", "los_enroute_class", "los_terminal_class", "traffic_s_class")


def _ring(coords, tr, fr, nd=1):
    out = []
    for x, y in coords:
        lon, lat = tr.transform(x, y)
        px, py = fr.to_xy(lat, lon)
        out.append([round(float(px), nd), round(float(py), nd)])
    return out


def load_layers(gpkg: str | Path, air: Airspace, simplify_m: float = 1.5) -> dict:
    import geopandas as gpd
    from pyproj import Transformer

    fr = LocalFrame(air.origin["lat"], air.origin["lon"])
    out: dict = {"name": Path(gpkg).stem}
    crs = None

    def read(layer):
        nonlocal crs
        g = gpd.read_file(gpkg, layer=layer)
        crs = g.crs
        return g

    tr_cache: dict = {}

    def tr():
        if "t" not in tr_cache:
            tr_cache["t"] = Transformer.from_crs(crs, 4326, always_xy=True)
        return tr_cache["t"]

    g = read("los_events")
    events = []
    for _, r in g.iterrows():
        (x, y), = _ring([(r.geometry.x, r.geometry.y)], tr(), fr, 2)
        events.append({"p": [x, y, round(float(r.z_m), 1)], "terminal": bool(r.terminal), "t0": float(r.t_start),
                       "t1": float(r.t_end), "d": round(float(r.min_dist_m), 1), "a": str(r.kind_a), "b": str(r.kind_b),
                       "hub": None if r.nearest_hub is None else str(r.nearest_hub)})
    out["los"] = events

    g = read("grid")
    cells = []
    for _, r in g.iterrows():
        ring = _ring(list(r.geometry.exterior.coords)[:-1], tr(), fr)
        c = {"ring": ring}
        for k in CELL_FIELDS:
            if k in g.columns:
                c[k] = round(float(r[k]), 2)
        for k in CLASS_FIELDS:
            if k in g.columns:
                c[k] = str(r[k])
        cells.append(c)
    out["cells"] = cells

    g = read("buildings")
    blds = []
    for _, r in g.iterrows():
        geom = r.geometry.simplify(simplify_m / 2)
        if geom.geom_type != "Polygon" or float(r.overflights) <= 0:
            continue
        blds.append({"id": int(r.osm_id), "h": round(float(r.height_m), 1), "n": int(r.overflights),
                     "by": [int(r.ovf_delivery), int(r.ovf_emergency), int(r.ovf_inspection)],
                     "ring": _ring(list(geom.exterior.coords)[:-1], tr(), fr)})
    out["buildings"] = blds

    g = read("corridor")
    rings = []
    for geom in g.geometry:
        simple = geom.simplify(simplify_m)
        for poly in (simple.geoms if simple.geom_type == "MultiPolygon" else [simple]):
            if poly.is_empty:
                continue
            rings.append({"ring": _ring(list(poly.exterior.coords)[:-1], tr(), fr),
                          "holes": [_ring(list(i.coords)[:-1], tr(), fr) for i in poly.interiors if i.length > 20]})
    out["corridor"] = rings

    g = read("hub_buffers")
    out["rings"] = [{"hub": str(r.hub), "radius": float(r.radius_m),
                     "ring": _ring(list(r.geometry.exterior.coords)[:-1], tr(), fr)} for _, r in g.iterrows()]
    out["counts"] = {"los": len(events), "los_terminal": sum(e["terminal"] for e in events),
                     "cells": len(cells), "buildings_overflown": len(blds)}
    return out
