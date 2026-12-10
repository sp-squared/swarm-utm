# GIS workflow

Turns a Tier A run into georeferenced layers and a spatial analysis: where does decentralized drone traffic
concentrate, where does it lose separation, who is overflown, who is not served. It sits beside the simulator and
changes nothing in it: `swarm_sim/gis/` is imported only by `scripts/gis_workflow.py` and `tests/test_gis.py`.

```bash
pip install -r requirements-gis.txt                         # geopandas, pyogrio, pyproj, libpysal, esda, networkx
python scripts/run_tier_a.py --world data/worlds/mini_town --seed 1 --rate-scale 5 --policy none --scheduler none
python scripts/run_tier_a.py --world data/worlds/mini_town --seed 1 --rate-scale 5 --policy orca --scheduler fcfs
python scripts/gis_workflow.py runs/mini_town_none_s1_x5 runs/mini_town_orca-fcfs_s1_x5   # ~15 s; compares the two
```

Output, per run, in `gis/<run>/` (untracked): `<run>.gpkg`, `figures/*.png`, `report.md`, `summary.json`,
`webmap.html`; for two runs also `gis/compare_<a>__<b>/` with `los_compare.png` and `comparison.json`.
`make gis` does the same for the two newest runs (`make gis RUNS="runs/a runs/b"` to choose).

## Georeferencing

The simulator works in a local east-north-up frame in metres about the airspace origin. `swarm_sim.osm.LocalFrame`
(the frame the OSM converter used) maps it back to WGS84, so every layer registers with OpenStreetMap. Analysis
runs in the UTM zone of the origin (EPSG:326xx or 327xx, chosen automatically). That is a metric CRS, so buffers,
areas and distances are in metres. Distances differ from the simulator's local metres by under 0.05 % over a 1-2 km
extract. For a larger area use more than one world; do not stretch one frame over a city (docs/osm.md).

## Layers (GeoPackage, metric CRS)

| layer | geometry | one row per |
|---|---|---|
| `extent`, `buildings`, `no_fly`, `roads`, `hubs`, `pads` | polygon / line / point | the world (from OSM + hubs file) |
| `flights` | line | flown mission: kind, hub, schedule status, ground delay, layer bumps, max altitude, `min_clearance_m` |
| `flights_3d` | line Z | the same tracks with altitude above ground as Z (ArcGIS Pro scene, QGIS 3D) |
| `los_events` | point | loss-of-separation event at its closest approach: other flight, duration, minimum distance, altitude, terminal / en-route, nearest hub |
| `requests` | point | every mission request at its target, flown or **rejected** (rejected ones are not in `missions.json`; they are regenerated from the seed and checked against `schedule.json`) |
| `grid` | polygon | fishnet cell: events, flight-seconds, requests, rejections, mean ground delay, building cover, tallest building, IDW delay, Gi* z / q / class |
| `hub_buffers`, `corridor`, `service_areas`, `delivery_od` | polygon / line | buffer rings, flown-corridor footprint, hub Thiessen areas with traffic and rejection totals, hub-to-target pairs with road and drone time |

Buildings also carry `overflights` (and per mission kind).

## What each analysis is, and where it is in the code

| GIS 135 method | analysis | function (`swarm_sim/gis/analysis.py`) |
|---|---|---|
| Spatial queries | terminal vs en-route events, events by nearest hub, flights by kind | `layers.los_layer`, `hub_buffer_table` |
| Buffering | 40 / 100 / 250 m rings around hubs (40 m is the simulator's terminal radius); 20 m flight corridor | `hub_buffer_table`, `corridor_footprint` |
| Overlay | flights x buildings (overflight exposure), flights and requests x zones, grid x buildings (cover) | `building_exposure`, `zone_exposure`, `grid_metrics` |
| Interpolation | inverse-distance-weighted ground delay surface from request points | `idw` |
| Network analysis | shortest road route hub to target vs simulated drone time, and its sensitivity to road speed | `road_vs_drone` |
| Surface analysis | flight height above the building-top surface; building height and cover per cell | `building_clearance`, `grid_metrics` |
| Spatial autocorrelation | global Moran's I; local Getis-Ord Gi* hot spots | `hotspots` |

Notes on how they are done, because the choices matter:

* **Hot spots** use the analytic Gi* z-score, with Benjamini-Hochberg false-discovery-rate correction across all
  cells (hot99 / hot95 at q < 0.01 / 0.05), as ArcGIS Hot Spot Analysis does. Gi* permutation p-values are not used:
  when events fall in a handful of cells they are degenerate. Only hot spots are drawn: a "cold" cell of a sparse
  count just means nothing happened there. If a variable has values in few cells (the report prints how many), read
  the statistics as descriptive and use more events or a larger `--cell`.
* **Road network:** road linework is noded at crossings and densified to 10 m, hubs and targets snap to it, and the
  snap distance is added at road speed. Bridges and tunnels are not distinguished. Road speed is free flow
  (`--road-kmh`, default 30): an assumption, so the report gives the share of trips the drone wins at 10, 20, 30 and
  50 km/h.
* **Exposure** is horizontal distance only (`--exposure-m`, default 50). It is a proxy for noise and privacy
  exposure, not a noise model.
* **Clearance** is split: transit flights (delivery, emergency) are held to the routing clearance; inspections fly
  close to their target building by design.

## Your own area and your own zones

```bash
python scripts/osm_to_world.py --fetch S W N E --name redlands --hubs configs/hubs_redlands.yaml   # 1-2 km box, needs network
python scripts/run_tier_a.py --world data/worlds/redlands --policy orca --scheduler fcfs
python scripts/gis_workflow.py runs/redlands_orca-fcfs_s1_x1 --basemap
```

All of that in one command, for a new city (`scripts/new_city.py`):

```bash
python scripts/new_city.py --name my_city --bbox S W N E          # fetch, suggest hubs, then STOP
# look at data/worlds/my_city/hub_candidates.png, edit configs/hubs_my_city.yaml if a spot is wrong, then:
python scripts/new_city.py --name my_city --from world            # world, Tier A (baseline and ORCA+FCFS), GIS, imagery
```

It stops at the first failing step and prints the command to carry on from there (`--from STEP`). `--osm FILE` uses a
downloaded extract (Overpass is often busy), `--seeds 1 2 3` and `--rate-scale` set the runs, `--no-basemap` skips the
OpenStreetMap tile layer. The suggested hubs only know about buildings and no-fly zones, which is why it stops for a
look. The PX4 flight (Docker) and the Cesium viewer are not run; the commands are printed at the end.

`--zones tracts.gpkg --zone-field GEOID` summarises traffic by any polygon layer (Census block groups, council
districts, school zones) instead of the hub Thiessen areas. The zone totals gain flight km per km2, requests and
rejection rate, and, with eight or more zones, the Spearman correlation of traffic density with each numeric column
the layer carries (income, population, and so on). That is the overlay a justice question needs: who is overflown, and
whose requests are rejected. The bundled `mini_town` has no demographics, so nothing here claims one.

`--basemap` adds the OpenStreetMap tile layer to `webmap.html`; leave it off for `mini_town`, which is synthetic.
Pass `--config` if the run overrode routing parameters (the rejected requests are regenerated from them).

## Limits

* Loss-of-separation thresholds (30 m horizontal and 10 m vertical), the cell size, the exposure distance and the road
  speed are study assumptions. Report them (they are in `summary.json`) and change them to see how results move.
* Everything is as accurate as the simulator and OSM. Tier A is kinematic; building heights and no-fly zones come from
  OSM tags (for US airspace the FAA UAS Facility Maps and TFRs are the authority).
* OpenStreetMap data is © OpenStreetMap contributors (ODbL): credit it on any figure, map or write-up.
