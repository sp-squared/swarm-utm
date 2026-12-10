"""GIS workflow for Tier A runs (docs/gis.md): runs/<run> -> gis/<run>/ with a GeoPackage, figures, report and web map.

    python scripts/gis_workflow.py runs/mini_town_orca-fcfs_s1_x5
    python scripts/gis_workflow.py runs/mini_town_none_s1_x5 runs/mini_town_orca-fcfs_s1_x5   # also compares the first two
    python scripts/gis_workflow.py runs/<run> --zones tracts.gpkg --zone-field GEOID          # your own zones (Census ...)

Needs the GIS stack: pip install -r requirements-gis.txt
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("runs", nargs="+", type=Path, help="run directories from run_tier_a.py (two or more: also compare the first two)")
ap.add_argument("--out", type=Path, default=ROOT / "gis", help="output root (default gis/)")
ap.add_argument("--world", type=Path, help="world directory (default data/worlds/<world in the run's metrics.json>)")
ap.add_argument("--config", type=Path, help="config the runs used (default configs/tier_a.yaml); needed to regenerate "
                "rejected requests when the run overrode routing parameters")
ap.add_argument("--cell", type=float, default=50.0, help="fishnet cell size, metres (default 50)")
ap.add_argument("--exposure-m", type=float, default=50.0, help="building exposure distance, metres (default 50)")
ap.add_argument("--road-kmh", type=float, default=30.0, help="free-flow road speed for the road-vs-drone comparison (default 30)")
ap.add_argument("--zones", type=Path, help="polygon layer (GeoPackage, shapefile, GeoJSON) to summarise traffic by, e.g. Census block groups")
ap.add_argument("--zone-field", default="zone", help="column of --zones that names each zone (default 'zone')")
ap.add_argument("--no-webmap", action="store_true")
ap.add_argument("--basemap", action="store_true", help="web map: add the OpenStreetMap tile layer (needs a real extract)")
args = ap.parse_args()

try:
    from swarm_sim.gis.workflow import compare_runs, process_run
except ImportError as e:
    sys.exit(f"{e}\nThe GIS workflow needs geopandas and friends: pip install -r requirements-gis.txt")

results = []
for r in args.runs:
    res = process_run(r, args.out, args.world, args.config, args.cell, args.exposure_m, args.road_kmh,
                      args.zones, args.zone_field, not args.no_webmap, args.basemap)
    s = res.summary
    ac = s["autocorrelation"]["los_all"]
    print(f"{res.run}: {s['sim']['los_events']['en_route']} en-route + {s['sim']['los_events']['terminal']} terminal LoS, "
          f"Moran's I (LoS) {ac['moran_I']:.2f} p {ac['moran_p']:.3f}, {ac['hot_cells']} hot cells -> {res.out}")
    results.append(res)
if len(results) >= 2:
    cmp = compare_runs(results[0], results[1], args.out)
    print(f"compare: LoS {cmp['los_events']['a']:.0f} -> {cmp['los_events']['b']:.0f}, "
          f"{cmp['cells_fewer']} cells fewer / {cmp['cells_more']} more -> {args.out}")
print(json.dumps({"outputs": [str(f.relative_to(ROOT)) if f.is_relative_to(ROOT) else str(f) for f in results[-1].files]}, indent=1))
