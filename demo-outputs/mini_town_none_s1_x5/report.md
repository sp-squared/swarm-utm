# GIS report: mini_town_none_s1_x5

World `mini_town`, seed 1, x5 demand, policy `none`, no scheduler. Metric CRS EPSG:32613. 172 flights flown, 172 completed, 62 en-route and 533 terminal loss-of-separation events (h < 30 m and v < 10 m: study assumptions).

## Spatial autocorrelation (fishnet, 50 m cells, queen contiguity, 999 permutations)

| variable | Moran's I | p | cells with values | Gi* hot cells (FDR 5 %) |
|---|---|---|---|---|
| los_all | 0.14 | 0.01 | 45 | 11 |
| los_enroute | 0.21 | 0.00 | 41 | 13 |
| los_terminal | 0.14 | 0.01 | 5 | 11 |
| traffic_s | 0.18 | 0.00 | 94 | 11 |

Moran's I > 0 with small p: values cluster in space. Gi* marks the cells that drive it (z-score, false-discovery-rate corrected over all cells). A constant variable (for example no en-route events at all) has no pattern and shows n/a. When a variable has values in only a handful of cells, treat the statistics as descriptive: use more events or a larger cell.

## Hub buffers

| hub | radius (m) | LoS events | share of all LoS | flights inside |
|---|---|---|---|---|
| west_depot | 40.00 | 356 | 0.60 | 97 |
| east_depot | 40.00 | 174 | 0.29 | 76 |
| west_depot | 100.00 | 362 | 0.61 | 104 |
| east_depot | 100.00 | 175 | 0.29 | 78 |
| west_depot | 250.00 | 382 | 0.64 | 124 |
| east_depot | 250.00 | 189 | 0.32 | 96 |

## Corridor footprint (20 m lateral buffer)

The flown tracks, buffered, cover 0.22 km² (54 % of the extent) and lie over 64 buildings.

## Building exposure (flights within 50 m, horizontal distance)

64 of 65 buildings have at least one flight within range; the most exposed has 98.

| building kind | buildings | mean flights | max flights |
|---|---|---|---|
| apartments | 9 | 39.22 | 71 |
| commercial | 15 | 38.60 | 67 |
| house | 10 | 31.20 | 54 |
| office | 8 | 40.88 | 78 |
| retail | 10 | 40.90 | 75 |
| school | 1 | 0.00 | 0 |
| yes | 12 | 47.42 | 98 |

## Hub service areas (Thiessen polygons, or the zones file you supplied)

| zone | km² | flight km | flights | flight km per km² | requests | rejected | rejection rate |
|---|---|---|---|---|---|---|---|
| west_depot | 0.24 | 68.30 | 149 | 284.62 | 110 | 0 | 0.00 |
| east_depot | 0.17 | 54.60 | 116 | 320.18 | 62 | 0 | 0.00 |

## Road network vs drone

150 delivered delivery / emergency flights. Road time = shortest road route (hub and target snapped to the network, median snap 40 m) at 30 km/h free flow; drone time = simulated take-off to arrival at the target. Median circuity 1.29, median road 53 s, median drone 97 s.

Share of trips where the drone is faster, by road speed: 10 km/h: 93 %, 20 km/h: 19 %, 30 km/h: 0 %, 50 km/h: 0 %.

## Clearance over the obstacle surface (building tops)

Minimum height above any building within 5 m, cruise-level samples (>= 15 m altitude). Routing requires 15 m.

| group | flights | min (m) | 5th pct (m) | median (m) | flights below required |
|---|---|---|---|---|---|
| transit | 128 | 21.99 | 22.00 | 25.00 | 0 |
| inspection | 22 | 2.83 | 2.88 | 9.70 | 20 |

Inspections fly close to their target building by design, so only the transit row is a check.

## Caveats

* Loss-of-separation thresholds, the 30 km/h road speed, the exposure distance and the cell size are study assumptions, not regulation. Change them and re-run.
* Exposure is horizontal distance only (no altitude, no noise model).
* The bundled `mini_town` is synthetic. Findings about a real place need a real OSM extract (docs/osm.md).
* Gi* cold spots of sparse counts mostly mean no events; read the hot spots.
* OpenStreetMap data © OpenStreetMap contributors (ODbL): credit it on any figure or map.
