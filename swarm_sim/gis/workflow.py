"""The GIS workflow end to end: one Tier A run -> gis/<run>/ (GeoPackage, figures, summary.json, report.md, web map).

    from swarm_sim.gis.workflow import process_run, compare_runs
    res = process_run("runs/mini_town_orca-fcfs_s1_x5")

See docs/gis.md for what each output is and which GIS 135 method it exercises.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import geopandas as gpd
import numpy as np

from . import analysis as A
from . import figures as F
from .analysis import clustering_verdict
from .layers import build_layers, load_run


@dataclass
class Result:
    run: str
    out: Path
    summary: dict
    layers: dict
    grid: gpd.GeoDataFrame
    files: list = field(default_factory=list)


def _clean(o):
    if isinstance(o, dict):
        return {str(k): _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if not np.isfinite(o) else float(o)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def _write_gpkg(path: Path, layers: dict):
    path.unlink(missing_ok=True)
    for name, gdf in layers.items():
        if len(gdf):
            gdf.to_file(path, layer=name, driver="GPKG")


def process_run(run_dir, out_root="gis", world=None, config=None, cell_m: float = A.CELL_M,
                exposure_m: float = A.EXPOSURE_M, road_kmh: float = A.ROAD_SPEED_KMH,
                zones=None, zone_field: str = "zone", webmap: bool = True, basemap: bool = False) -> Result:
    run = load_run(run_dir, world, config)
    out = Path(out_root) / run.name
    (out / "figures").mkdir(parents=True, exist_ok=True)
    layers = build_layers(run)
    has_sched = run.schedule is not None
    rejected = bool((layers["requests"]["status"] == "rejected").any())

    # --- fishnet, hot spots (Moran's I, Gi*), interpolation
    grid = A.fishnet(layers["extent"], cell_m)
    g = A.grid_metrics(grid, run, layers)
    stats = {}
    for col in ["los_all", "los_enroute", "los_terminal", "traffic_s"] + (["rej_n"] if rejected else []):
        g, stats[col] = A.hotspots(g, col)
    if has_sched:
        g["delay_idw_s"] = A.idw(layers["requests"], "ground_delay_s", g.geometry.centroid)

    # --- buffers, corridors
    buf_rows, buf_poly = A.hub_buffer_table(layers)
    lateral = float((run.config.get("intent") or {}).get("lateral_buffer_m", 20.0))
    corr = A.corridor_footprint(layers, lateral)
    corridor_gdf = corr.pop("geometry", None)

    # --- overlay: building exposure, service areas (or user zones)
    layers["buildings"] = A.building_exposure(layers, exposure_m)
    if zones is not None:
        zgdf = gpd.read_file(zones)
        if zone_field != "zone":
            zgdf = zgdf.rename(columns={zone_field: "zone"})
        zgdf["zone"] = zgdf["zone"].astype(str)
    else:
        zgdf = A.service_areas(layers)
    zones_out, zone_corr = A.zone_exposure(layers, zgdf)

    # --- network and surface analysis
    od, road = A.road_vs_drone(run, layers, road_kmh)
    clear, clear_sum = A.building_clearance(run, layers)
    layers["flights"]["min_clearance_m"] = layers["flights"]["mission"].map(clear)

    # --- write
    gpkg = out / f"{run.name}.gpkg"
    out_layers = {k: v for k, v in layers.items()} | {"grid": g, "hub_buffers": buf_poly, "service_areas": zones_out}
    if corridor_gdf is not None:
        out_layers["corridor"] = corridor_gdf
    if len(od):
        out_layers["delivery_od"] = od
    _write_gpkg(gpkg, out_layers)
    files = [gpkg]

    # --- figures
    tag = f"{run.name}  ({run.metrics['params']['policy']}{', fcfs' if has_sched else ''}; seed {run.metrics['seed']}, x{run.metrics['rate_scale']:g} demand)"
    figs = out / "figures"
    F.plot_hotspots(layers, g, stats, figs / "hotspots.png", tag)
    F.plot_exposure(layers, layers["buildings"], figs / "exposure.png",
                    f"Overflight exposure: distinct flights within {exposure_m:g} m of each building\n{tag}", exposure_m)
    F.plot_requests(layers, zones_out, figs / "requests.png", f"Requests by target and hub service area\n{tag}")
    files += [figs / "hotspots.png", figs / "exposure.png", figs / "requests.png"]
    if has_sched:
        F.plot_delay(layers, g, figs / "delay.png", f"Scheduler ground delay, interpolated from request targets (IDW)\n{tag}")
        files.append(figs / "delay.png")
    if len(od) > 2:
        F.plot_road_vs_drone(od, figs / "road_vs_drone.png", road_kmh, f"Drone vs road trip time\n{tag}")
        files.append(figs / "road_vs_drone.png")

    m = run.metrics
    summary = _clean({
        "run": run.name, "crs": run.crs, "world": m["world"], "seed": m["seed"], "rate_scale": m["rate_scale"],
        "policy": m["params"]["policy"], "scheduler": has_sched,
        "sim": {"missions_flown": m["missions"], "completed": m["completed"], "los_events": m["los_events"],
                "schedule": m.get("schedule")},
        "assumptions": {"cell_m": cell_m, "exposure_m": exposure_m, "road_speed_kmh": road_kmh,
                        "corridor_lateral_m": lateral, "buffer_radii_m": list(A.BUFFER_RADII_M),
                        "h_sep_m": m["assumptions"]["h_sep_m"], "v_sep_m": m["assumptions"]["v_sep_m"]},
        "grid": {"cells": len(g), "nx": grid.nx, "ny": grid.ny},
        "autocorrelation": stats,
        "hub_buffers": buf_rows,
        "corridor": corr,
        "building_heights": {"total": len(layers["buildings"]),
                             "default": int((layers["buildings"]["height_source"] == "default").sum())},
        "building_exposure": {
            "buildings": len(layers["buildings"]),
            "with_overflight": int((layers["buildings"]["overflights"] > 0).sum()),
            "max": int(layers["buildings"]["overflights"].max()),
            "by_kind": layers["buildings"].groupby("kind")["overflights"].agg(["count", "mean", "max"]).round(2)
                       .reset_index().to_dict("records"),
            "top5": layers["buildings"].nlargest(5, "overflights")[["osm_id", "kind", "height_m", "overflights"]]
                    .to_dict("records")},
        "zones": zones_out.drop(columns="geometry").to_dict("records"),
        "zone_correlations": zone_corr,
        "road_vs_drone": road,
        "clearance": clear_sum,
    })
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    (out / "report.md").write_text(_report(summary))
    files += [out / "summary.json", out / "report.md"]
    if webmap:
        from .webmap import write_webmap
        files.append(write_webmap(out / "webmap.html", layers | {"grid": g, "service_areas": zones_out}, run,
                                  basemap=basemap))
    return Result(run.name, out, summary, layers, g, files)


def compare_runs(a: Result, b: Result, out_root="gis") -> dict:
    """Spatial comparison of two runs on the same world: events per cell side by side and the difference (B - A)."""
    if len(a.grid) != len(b.grid):
        raise ValueError("runs use different grids (different world or --cell)")
    out = Path(out_root) / f"compare_{a.run}__{b.run}"
    out.mkdir(parents=True, exist_ok=True)
    F.plot_compare(a.layers, a.grid, b.grid, a.run, b.run, out / "los_compare.png")
    if a.grid["los_enroute"].sum() + b.grid["los_enroute"].sum() > 0:
        F.plot_compare(a.layers, a.grid, b.grid, a.run, b.run, out / "los_enroute_compare.png", "los_enroute",
                       "en-route events")
    d = b.grid["los_all"].to_numpy() - a.grid["los_all"].to_numpy()
    cmp = _clean({
        "a": a.run, "b": b.run,
        "los_events": {"a": float(a.grid["los_all"].sum()), "b": float(b.grid["los_all"].sum())},
        "cells_fewer": int((d < 0).sum()), "cells_more": int((d > 0).sum()), "cells_same": int((d == 0).sum()),
        "autocorrelation_los_all": {"a": a.summary["autocorrelation"]["los_all"], "b": b.summary["autocorrelation"]["los_all"]},
        "hub_buffers": {"a": a.summary["hub_buffers"], "b": b.summary["hub_buffers"]},
        "road_vs_drone": {"a": a.summary["road_vs_drone"], "b": b.summary["road_vs_drone"]},
        "zones": {"a": a.summary["zones"], "b": b.summary["zones"]}})
    (out / "comparison.json").write_text(json.dumps(cmp, indent=1))
    return cmp


# ------------------------------------------------------------------ report
def _fmt(v, nd=2):
    return "n/a" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def _table(rows: list, cols: list, heads: list | None = None) -> str:
    heads = heads or cols
    out = ["| " + " | ".join(heads) + " |", "|" + "---|" * len(cols)]
    out += ["| " + " | ".join(_fmt(r.get(c)) for c in cols) + " |" for r in rows]
    return "\n".join(out)


def _report(s: dict) -> str:
    a, sim = s["assumptions"], s["sim"]
    lines = [f"# GIS report: {s['run']}", "",
             f"World `{s['world']}`, seed {s['seed']}, x{s['rate_scale']:g} demand, policy `{s['policy']}`"
             f"{', FCFS scheduler' if s['scheduler'] else ', no scheduler'}. Metric CRS {s['crs']}. "
             f"{sim['missions_flown']} flights flown, {sim['completed']} completed, "
             f"{sim['los_events']['en_route']} en-route and {sim['los_events']['terminal']} terminal loss-of-separation "
             f"events (h < {a['h_sep_m']:g} m and v < {a['v_sep_m']:g} m: study assumptions).", ""]
    if sim.get("schedule"):
        sc = sim["schedule"]
        lines += [f"Scheduler: {sc['requests']} requests, {sc['accepted']} accepted, {sc['accepted_uncertified']} accepted "
                  f"uncertified, {sc['rejected']} rejected.", ""]
    hb = s["hub_buffers"]
    r0 = min(r["radius_m"] for r in hb)
    near = sum(r["los_events"] for r in hb if r["radius_m"] == r0)
    total = sim["los_events"]["en_route"] + sim["los_events"]["terminal"]
    lines += ["## Spatial autocorrelation (fishnet, " + f"{a['cell_m']:g} m cells, queen contiguity, 999 permutations)", "",
              _table([{"variable": k} | v | {"verdict": clustering_verdict(v)} for k, v in s["autocorrelation"].items()],
                     ["variable", "moran_I", "moran_z", "verdict", "cells_with_values", "hot_cells"],
                     ["variable", "Moran's I", "z", "global pattern", "cells with values", "Gi* hot cells (FDR 5 %)"]), "",
              "Global Moran's I says whether values cluster across the whole area (z > 1.96). Gi* marks where: each cell "
              "is compared with its neighbourhood (z-score, false-discovery-rate corrected over all cells), so a hot cell "
              "can be an empty cell next to a very busy one. A constant variable (for example no en-route events at all) "
              "has no pattern and shows n/a. When a variable has values in only a handful of cells, treat the statistics "
              "as descriptive: use more events or a larger cell.", "",
              "## Hub buffers", "",
              f"{near} of {total} loss-of-separation events ({100 * near / max(total, 1):.0f} %) lie within {r0:g} m of a hub.", "",
              _table(hb, ["hub", "radius_m", "los_events", "los_share", "flights_inside"],
                     ["hub", "radius (m)", "LoS events", "share of all LoS", "flights inside"]), "",
              f"## Corridor footprint ({s['corridor']['lateral_m']:g} m lateral buffer)", "",
              f"The flown tracks, buffered, cover {s['corridor']['area_km2']:.2f} km² "
              f"({100 * s['corridor']['share_of_extent']:.0f} % of the extent) and lie over "
              f"{s['corridor']['buildings_under']} buildings.", "",
              f"## Building exposure (flights within {a['exposure_m']:g} m, horizontal distance)", "",
              f"{s['building_exposure']['with_overflight']} of {s['building_exposure']['buildings']} buildings have at least "
              f"one flight within range; the most exposed has {s['building_exposure']['max']}.", "",
              _table(s["building_exposure"]["by_kind"], ["kind", "count", "mean", "max"],
                     ["building kind", "buildings", "mean flights", "max flights"]), "",
              "## Hub service areas (Thiessen polygons, or the zones file you supplied)", "",
              _table(s["zones"], ["zone", "area_km2", "flight_km", "km_per_km2", "req_n", "rej_n", "delay_mean_s", "delayed_share"],
                     ["zone", "km²", "flight km", "flight km per km²", "requests", "rejected", "mean ground delay (s)",
                      "share delayed"]), ""]
    if s["zone_correlations"]:
        lines += ["Spearman correlation of flight density with the zone attributes:", "",
                  _table(s["zone_correlations"], ["attribute", "spearman_rho", "p", "n"]), ""]
    rd = s["road_vs_drone"]
    if rd:
        lines += ["## Road network vs drone", "",
                  f"{rd['n']} delivered delivery / emergency flights. Road time = shortest road route (hub and target snapped "
                  f"to the network, median snap {rd['median_snap_m']:.0f} m) at {rd['speed_kmh']:g} km/h free flow; drone time = "
                  "simulated take-off to arrival at the target. Median circuity "
                  f"{rd['median_circuity']:.2f}, median road {rd['median_road_s']:.0f} s, median drone {rd['median_drone_s']:.0f} s.", "",
                  "Share of trips where the drone is faster in flight time, by road speed: " +
                  ", ".join(f"{k} km/h: {100 * v:.0f} %" for k, v in rd["faster_share_by_road_kmh"].items()) + ".", ""]
        if rd["median_delay_s"] > 0:
            lines += [f"The scheduler also holds flights on the ground (median {rd['median_delay_s']:.0f} s here). Counting "
                      f"that wait, the median drone trip takes {rd['median_e2e_s']:.0f} s from request release to arrival, and "
                      "the drone is faster on: " +
                      ", ".join(f"{k} km/h: {100 * v:.0f} %" for k, v in rd["faster_share_e2e_by_road_kmh"].items()) + ".", ""]
    c = s["clearance"]
    lines += ["## Clearance over the obstacle surface (building tops)", "",
              f"Minimum height above any building within {c['radius_m']:g} m. Transit flights are measured on their cruise "
              f"legs (descents at pads and drop points are vertical segments the router checks separately); inspections on "
              f"every sample at or above {c['min_alt_m']:g} m. Routing requires {c['required_m']:g} m.", "",
              _table([{"group": k} | c[k] for k in ("transit", "inspection")],
                     ["group", "flights", "min_m", "p5_m", "median_m", "below_required"],
                     ["group", "flights", "min (m)", "5th pct (m)", "median (m)", "flights below required"]), "",
              "Inspections fly close to their target building by design, so only the transit row is a check.", "",
              "## Caveats", "",
              "* Loss-of-separation thresholds, the 30 km/h road speed, the exposure distance and the cell size are study "
              "assumptions, not regulation. Change them and re-run.",
              "* Exposure is horizontal distance only (no altitude, no noise model).",
              f"* Building heights: {s['building_heights']['default']} of {s['building_heights']['total']} buildings have a "
              "type-default height (OSM has no height or levels tag for them), so clearance and the obstacle surface rest on "
              "assumed heights.",
              "* `service` roads (alleys, parking aisles) count as drivable at the road speed and one-way streets are ignored, "
              "both of which favour the road side of the road-vs-drone comparison.",
              "* Gi* cold spots of sparse counts mostly mean no events; read the hot spots.",
              "* OpenStreetMap data © OpenStreetMap contributors (ODbL): credit it on any figure or map.", ""]
    return "\n".join(lines)
