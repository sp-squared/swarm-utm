"""GIS workflow (swarm_sim/gis): georeferencing, grid conservation, statistics, network, end to end.

Skipped when the optional GIS stack is missing (pip install -r requirements-gis.txt).
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

pytest.importorskip("geopandas")
pytest.importorskip("esda")
pytest.importorskip("networkx")

import geopandas as gpd  # noqa: E402
import pyogrio  # noqa: E402
from shapely.geometry import LineString, box  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.gis import analysis as A  # noqa: E402
from swarm_sim.gis.layers import build_layers, load_run  # noqa: E402
from swarm_sim.gis.workflow import clustering_verdict, process_run  # noqa: E402

WORLD = ROOT / "data/worlds/mini_town"


@pytest.fixture(scope="module")
def run_dir(tmp_path_factory):
    """A short x6 Tier A run with the FCFS scheduler and no ground delay allowed, so some requests are rejected."""
    tmp = tmp_path_factory.mktemp("gis_run")
    cfg = yaml.safe_load((ROOT / "configs/tier_a.yaml").read_text())
    cfg["duration_s"] = 300
    cfg["scheduler_params"]["max_delay_s"] = 0
    (tmp / "cfg.yaml").write_text(yaml.safe_dump(cfg))
    subprocess.run([sys.executable, str(ROOT / "scripts/run_tier_a.py"), "--world", str(WORLD), "--config",
                    str(tmp / "cfg.yaml"), "--seed", "2", "--rate-scale", "6", "--policy", "orca", "--scheduler", "fcfs",
                    "--out", str(tmp / "runs")], cwd=ROOT, check=True, capture_output=True)
    (run,) = (tmp / "runs").iterdir()
    return run


def cfg_of(run_dir: Path) -> Path:
    return run_dir.parent.parent / "cfg.yaml"                      # tmp/runs/<run> -> tmp/cfg.yaml


@pytest.fixture(scope="module")
def run(run_dir):
    return load_run(run_dir, config=cfg_of(run_dir))


@pytest.fixture(scope="module")
def layers(run):
    return build_layers(run)


# ------------------------------------------------------------------ layers
def test_layers_are_metric_and_consistent(run, layers):
    assert run.crs == "EPSG:32613"                                       # mini_town sits in UTM zone 13N
    assert all(g.crs.to_epsg() == 32613 for g in layers.values())
    assert len(layers["los_events"]) == len(run.events["los"])
    assert len(layers["flights"]) <= len(run.missions)
    ext = layers["extent"]
    assert abs(ext.total_bounds[2] - ext.total_bounds[0] - 760) < 5     # bounds are 760 m wide (+-380 m)


def test_georeference_round_trip(run, layers):
    """A hub placed by the layer builder inverts to the lat/lon the OSM frame gives for its local metres."""
    h = layers["hubs"].to_crs(4326).iloc[0]
    lat, lon = run.frame.to_latlon(run.air.hubs[0].x, run.air.hubs[0].y)
    assert abs(h.geometry.y - float(lat)) < 1e-8 and abs(h.geometry.x - float(lon)) < 1e-8
    # metric distances agree with the simulator's local metres to well under a metre per kilometre
    d = layers["hubs"].geometry.iloc[0].distance(layers["hubs"].geometry.iloc[1])
    a, b = run.air.hubs[:2]
    assert abs(d - np.hypot(a.x - b.x, a.y - b.y)) < 0.05 * 1e-2 * d + 0.5


def test_rejected_requests_regenerated_and_matched(run, layers):
    req = layers["requests"]
    rej = int((req["status"] == "rejected").sum())
    assert rej == run.schedule["rejected"] > 0                           # the fixture forces rejections
    assert len(req) == run.schedule["requests"]
    assert req[req["status"] == "rejected"]["mission"].eq(-1).all()


# ------------------------------------------------------------------ grid and statistics
def test_grid_conserves_events_and_traffic(run, layers):
    g = A.grid_metrics(A.fishnet(layers["extent"], 50.0), run, layers)
    assert g["los_all"].sum() == len(layers["los_events"])
    assert g["los_enroute"].sum() + g["los_terminal"].sum() == g["los_all"].sum()
    k, i = np.nonzero(~np.isnan(run.tracks[:, :, 0]) & (np.nan_to_num(run.tracks[:, :, 2], nan=-1) > 0.5))
    assert abs(g["traffic_s"].sum() - len(k) * run.log_dt) < 1e-6
    assert g["req_n"].sum() == len(layers["requests"]) and g["rej_n"].sum() == run.schedule["rejected"]


def test_hotspots_detects_planted_cluster_and_handles_constant():
    ext = gpd.GeoDataFrame(geometry=[box(0, 0, 1000, 1000)], crs=32613)
    grid = A.fishnet(ext, 50.0)
    g = grid.gdf.copy()
    g["v"] = np.random.default_rng(0).poisson(0.2, len(g)).astype(float)
    centre = (g["ix"] == 10) & (g["iy"] == 10)
    near = (abs(g["ix"] - 10) <= 1) & (abs(g["iy"] - 10) <= 1)
    g.loc[near, "v"] += 30.0
    out, st = A.hotspots(g, "v")
    assert st["moran_I"] > 0.2 and st["moran_p"] < 0.01
    assert out.loc[centre, "v_class"].iloc[0] in ("hot95", "hot99")
    assert (out.loc[(g["ix"] < 3) & (g["iy"] < 3), "v_class"] != "hot99").all()
    g["c"] = 0.0
    out, st = A.hotspots(g, "c")
    assert (out["c_class"] == "ns").all() and np.isnan(st["moran_I"])


def test_idw_exact_at_samples_and_bounded():
    pts = gpd.GeoDataFrame({"v": [10.0, 20.0, 40.0]}, geometry=gpd.points_from_xy([0, 100, 200], [0, 0, 0]), crs=32613)
    est = A.idw(pts, "v", gpd.GeoSeries(gpd.points_from_xy([0, 150, 250], [0, 0, 0]), crs=32613))
    assert abs(est[0] - 10.0) < 1e-3 and est.min() >= 10 and est.max() <= 40


# ------------------------------------------------------------------ network
def test_road_graph_nodes_crossings_without_shared_vertex():
    """Two roads that cross but share no vertex (the bundled fixture's roads) must still connect."""
    roads = gpd.GeoDataFrame(geometry=[LineString([(0, 0), (100, 0)]), LineString([(50, -50), (50, 50)])], crs=32613)
    g = A._road_graph(roads)
    import networkx as nx
    assert nx.is_connected(g)
    d = nx.shortest_path_length(g, (0.0, 0.0), (50.0, 50.0), weight="weight")
    assert abs(d - 100.0) < 1e-6


# ------------------------------------------------------------------ analysis on the run
def test_clearance_transit_respects_routing(run, layers):
    _, c = A.building_clearance(run, layers)
    assert c["transit"]["below_required"] == 0 and c["transit"]["min_m"] >= c["required_m"]


def test_exposure_and_zones(run, layers):
    b = A.building_exposure(layers, 50.0)
    assert len(b) == len(layers["buildings"]) and (b["overflights"] >= 0).all()
    z, _ = A.zone_exposure(layers, A.service_areas(layers))
    assert z["req_n"].sum() == len(layers["requests"])
    assert abs(z["area_km2"].sum() * 1e6 - layers["extent"].area.iloc[0]) < 1.0       # Thiessen areas tile the extent
    assert {"delay_mean_s", "delayed_share"} <= set(z.columns)


def test_road_vs_drone_counts_ground_delay(run, layers):
    od, summ = A.road_vs_drone(run, layers)
    assert len(od) > 0 and np.allclose(od["e2e_s"], od["drone_s"] + od["delay_s"])
    assert (od["delay_s"] >= 0).all() and summ["median_e2e_s"] >= summ["median_drone_s"] - 1e-9


def test_clustering_verdict_needs_a_significant_z():
    """Moran's I of ~0 must not be reported as clustering, whatever the permutation p-value says."""
    assert clustering_verdict({"moran_I": 0.0025, "moran_z": 0.28, "moran_p": 0.049}) == "no significant clustering"
    assert clustering_verdict({"moran_I": 0.3, "moran_z": 4.1}) == "clustered"
    assert clustering_verdict({"moran_I": float("nan"), "moran_z": None}) == "no pattern (constant)"


# ------------------------------------------------------------------ end to end
def test_process_run_writes_everything(run_dir, tmp_path):
    res = process_run(run_dir, tmp_path, config=cfg_of(run_dir), webmap=True)
    for f in res.files:
        assert f.exists() and f.stat().st_size > 0, f
    gp = [f for f in res.files if f.suffix == ".gpkg"][0]
    names = {n for n, _ in pyogrio.list_layers(gp)}
    assert {"buildings", "flights", "flights_3d", "los_events", "requests", "grid", "service_areas", "hubs"} <= names
    assert pyogrio.read_info(gp, layer="flights_3d")["geometry_type"] == "LineString Z"
    assert pyogrio.read_info(gp, layer="los_events")["features"] == len(res.layers["los_events"])
    s = json.loads((res.out / "summary.json").read_text())
    assert s["crs"] == "EPSG:32613" and s["autocorrelation"]["los_all"]["moran_I"] is not None
    assert "Gi*" in (res.out / "report.md").read_text()
    assert "L.geoJSON" in (res.out / "webmap.html").read_text()
