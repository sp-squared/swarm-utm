# GIS report: mini_town_orca-fcfs_s1_x5

World `mini_town`, seed 1, x5 demand, policy `orca`, FCFS scheduler. Metric CRS EPSG:32613. 144 flights flown, 144 completed, 0 en-route and 313 terminal loss-of-separation events (h < 30 m and v < 10 m: study assumptions).

Scheduler: 172 requests, 136 accepted, 8 accepted uncertified, 28 rejected.

## Spatial autocorrelation (fishnet, 50 m cells, queen contiguity, 999 permutations)

| variable | Moran's I | p | cells with values | Gi* hot cells (FDR 5 %) |
|---|---|---|---|---|
| los_all | 0.12 | 0.01 | 5 | 11 |
| los_enroute | n/a | n/a | n/a | 0 |
| los_terminal | 0.12 | 0.01 | 5 | 11 |
| traffic_s | 0.13 | 0.01 | 94 | 11 |
| rej_n | 0.08 | 0.02 | 22 | 10 |

Moran's I > 0 with small p: values cluster in space. Gi* marks the cells that drive it (z-score, false-discovery-rate corrected over all cells). A constant variable (for example no en-route events at all) has no pattern and shows n/a. When a variable has values in only a handful of cells, treat the statistics as descriptive: use more events or a larger cell.

## Hub buffers

| hub | radius (m) | LoS events | share of all LoS | flights inside |
|---|---|---|---|---|
| west_depot | 40.00 | 199 | 0.64 | 80 |
| east_depot | 40.00 | 113 | 0.36 | 64 |
| west_depot | 100.00 | 200 | 0.64 | 84 |
| east_depot | 100.00 | 113 | 0.36 | 64 |
| west_depot | 250.00 | 200 | 0.64 | 101 |
| east_depot | 250.00 | 113 | 0.36 | 79 |

## Corridor footprint (20 m lateral buffer)

The flown tracks, buffered, cover 0.22 km² (54 % of the extent) and lie over 64 buildings.

## Building exposure (flights within 50 m, horizontal distance)

64 of 65 buildings have at least one flight within range; the most exposed has 78.

| building kind | buildings | mean flights | max flights |
|---|---|---|---|
| apartments | 9 | 31.33 | 56 |
| commercial | 15 | 30.40 | 57 |
| house | 10 | 24.80 | 36 |
| office | 8 | 32.50 | 58 |
| retail | 10 | 32.60 | 62 |
| school | 1 | 0.00 | 0 |
| yes | 12 | 37.83 | 78 |

## Hub service areas (Thiessen polygons, or the zones file you supplied)

| zone | km² | flight km | flights | flight km per km² | requests | rejected | rejection rate |
|---|---|---|---|---|---|---|---|
| west_depot | 0.24 | 55.26 | 123 | 230.28 | 110 | 16 | 0.15 |
| east_depot | 0.17 | 44.44 | 93 | 260.60 | 62 | 12 | 0.19 |

## Road network vs drone

128 delivered delivery / emergency flights. Road time = shortest road route (hub and target snapped to the network, median snap 40 m) at 30 km/h free flow; drone time = simulated take-off to arrival at the target. Median circuity 1.27, median road 51 s, median drone 121 s.

Share of trips where the drone is faster, by road speed: 10 km/h: 84 %, 20 km/h: 5 %, 30 km/h: 0 %, 50 km/h: 0 %.

## Clearance over the obstacle surface (building tops)

Minimum height above any building within 5 m, cruise-level samples (>= 15 m altitude). Routing requires 15 m.

| group | flights | min (m) | 5th pct (m) | median (m) | flights below required |
|---|---|---|---|---|---|
| transit | 106 | 21.99 | 22.00 | 37.00 | 0 |
| inspection | 16 | 2.83 | 2.96 | 9.95 | 15 |

Inspections fly close to their target building by design, so only the transit row is a check.

## Caveats

* Loss-of-separation thresholds, the 30 km/h road speed, the exposure distance and the cell size are study assumptions, not regulation. Change them and re-run.
* Exposure is horizontal distance only (no altitude, no noise model).
* The bundled `mini_town` is synthetic. Findings about a real place need a real OSM extract (docs/osm.md).
* Gi* cold spots of sparse counts mostly mean no events; read the hot spots.
* OpenStreetMap data © OpenStreetMap contributors (ODbL): credit it on any figure or map.
