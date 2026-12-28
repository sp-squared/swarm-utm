# Godot viewer (twin on streamed terrain)

A third way to watch a twin run, beside Gazebo (`docs/visualization.md`) and CesiumJS (`docs/cesium.md`): a Godot 4
project in `godot/` that streams open elevation tiles around the world's origin and draws the twin on them. It is a
client of the CesiumJS viewer's WebSocket, so nothing on the Python side changes. Display only: nothing in the twin
reads from it.

```
twin run (runs_twin/<run>)  ->  scripts/cesium_view.py  --WebSocket-->  CesiumJS page and/or Godot (godot/)
live twin (run_twin.py --cesium) ------------------------^              terrain: AWS Terrain Tiles (no key)
```

Unlike the CesiumJS page it needs no Cesium ion account or token: elevation comes from the public AWS Terrain Tiles
(USGS 3DEP over the US) and optional imagery from the USGS National Map. Buildings are the sim's own OSM footprints and
heights (the ones its clearance checks use), sent by the server after `hello`, or read from the world folder when no
feed runs. In exchange there are no photorealistic tiles. It is the starting point for a game-engine twin: Godot gives physics, cameras,
input and desktop builds that a browser page does not.

![mini_town replay in Godot: buildings, intent boxes and the twin's predictions](figures/godot_buildings_predictions.png)

## Run it

1. Install Godot 4.8 (standard build). Import `godot/project.godot` once in Godot's project list.
2. Start a feed. Replay (on the host, no Docker; `CESIUM_ION_TOKEN` is not needed for Godot, ignore the warning):

   ```powershell
   pip install -r requirements-cesium.txt
   python scripts/cesium_view.py runs_twin/<run>
   python scripts/cesium_view.py runs_twin/<run> --gis gis/<A>/<A>.gpkg gis/<B>/<B>.gpkg   # with GIS layers
   ```

   Live: `run_twin.py ... --cesium` as in `docs/cesium.md` (with Docker, publish port 8765 and use
   `--cesium-host 0.0.0.0`).
3. Press Play (F5) in Godot. It connects to `ws://127.0.0.1:8765` (`godot/terrain_config.cfg`, `[swarm]`), moves the
   terrain to the world's origin from the server's `hello`, and frames the world from the south.

Without a feed, the viewer draws the world from its folder: the buildings, hubs and no-fly volumes Gazebo shows,
from `data/worlds/redlands_downtown/airspace.json` by default (`[swarm] world`, or `--world=<folder or json>`;
`--no-world` turns it off). Make the folder once, if you haven't (it is git-ignored, so a fresh clone lacks it):

```bash
python fetch_osm.py                                  # OSM extract of downtown Redlands -> data/osm/redlands_downtown.osm
python scripts/osm_to_world.py --osm data/osm/redlands_downtown.osm --name redlands_downtown \
  --hubs configs/hubs_redlands_downtown.yaml
```

A feed that connects later replaces the world and keeps the camera where it is when it is the same world.

Or from a terminal: `godot --path godot -- --swarm=ws://127.0.0.1:8765 --swarm-seek=900 --swarm-follow=3`
(`--swarm-gis=hot,exposure,los,corridor,rings` switches GIS layers on at start).

Each Godot window, like each browser tab, has its own replay clock on the server.

### Keys

| Key | Action |
|---|---|
| Right mouse (hold) or Tab, W A S D, Q / E, Shift, wheel | Fly the camera |
| K | Orbit the ground point in the middle of the screen, circling slowly (no feed needed); right mouse turns and tilts, wheel zooms, a move key or K again flies on |
| P | Play / pause (replay) |
| R | Restart (replay) |
| , and . | Seek 30 s back / forward (replay) |
| [ and ] | Half / double speed (replay) |
| F | Chase the next drone; Esc stops |
| B, T, L | Intent boxes, trails, labels on / off |
| N | The twin's predictions on / off |
| O | Buildings on / off |
| G | GIS cells: off, LoS all / en-route / terminal, traffic, ground delay, Gi* hot spots |
| E, V, C, H | GIS building exposure, LoS events, flown corridor, hub buffers on / off |
| J | LoS events up to the replay time only |
| Y | Next GIS set (with several `--gis` files) |

## What it draws

* **Drones**: a small quadrotor (`drone_span_m`, default 6 m to be visible from afar; 0.75 m is a real x500), green
  while conforming and red when not, nose along the heading, tilted by `lean` when the run has it (PX4), with a label
  and a 45 s trail. Labels are hidden for drones still on their pads.
* **Hubs and pads**, the **world bounds** (yellow), **no-fly volumes** (red prisms, floor to ceiling) and the **intent
  boxes** in force (blue certified, orange not), refreshed about once a second like the page.
* **Chase camera** (F, or `--swarm-follow=ID`):

  ![Chase camera on drone 13 inside its intent boxes](figures/godot_chase.png)

* **Buildings**: the sim's OSM footprints extruded from base to top, in Gazebo's per-building greys with flat faces,
  casting sun shadows on the ground (`[lighting]`; the sun is Gazebo's, high in the south-east). The top is measured
  from the ground at the footprint's centre, and walls reach down to the lowest ground under it, so none float on a
  slope. The summary of a world (`data/worlds/<name>/summary.json`) says how many heights are per-type defaults.
* **Predictions**: a cyan line from each drone through the twin's +10 / 30 / 60 s positions, with a cross at each,
  fading with time ahead. They come every 10 s of sim time, and the last ones stay until the next.
* **GIS layers** (`--gis`, as in the page): 50 m cells on the ground by a metric (one-hue ramp) or the Gi* hot spots
  (99 / 95 / 90 %), building exposure (footprints at the sim's height shaded by flights within 50 m), LoS events (amber
  terminal, magenta en-route, bigger = closer; optionally only up to the replay time), the 20 m flown-corridor
  footprint (outline, filled where it has no holes) and the hub buffers. The legend is in the HUD. The same caution as
  the page: the GIS runs are Tier A studies, not the flights you are replaying, unless you made them from that run.
* **HUD**: connection, sim time, play state and speed, drone count, non-conforming count, predictions, buildings, the
  GIS legend, the server's events.

![GIS layers: Gi* hot spots, building exposure, LoS events and hub buffers](figures/godot_gis.png)

## Street-level ground: 1 m USGS 3DEP tiles

AWS Terrain Tiles stop at z15, about 16 m between vertices, so curbs, freeway cuts and the terraced hills south of
downtown are smoothed away. `scripts/build_dem_tiles.py` samples the USGS 3DEP 1 m DEM (bare-earth lidar) onto the
same Terrarium tile grid at z16-z17, and the viewer uses those tiles inside their area and AWS everywhere else:

```bash
pip install -r requirements-dem.txt                 # rasterio, pyproj, pillow
python scripts/build_dem_tiles.py                   # downtown Redlands, 3 km around: 845 tiles, about 50 MB, about a minute
python scripts/build_dem_tiles.py --radius 5000     # bigger area
python scripts/build_dem_tiles.py --lat .. --lon .. --dem a.tif b.tif --out <folder>   # elsewhere, your own DEMs
```

* **Source**: the Redlands preset reads six 10 km 1 m DEM tiles (lidar project CA SoCal Wildfires B1 2018) from the
  public USGS bucket. They are cloud-optimized GeoTIFFs, so only the area asked for is downloaded. No account or key.
  For another US area, find its 1 m tiles in the National Map downloader and pass them with `--dem`.
* **Output**: `godot/dem_tiles/{z}/{x}/{y}.png` plus `tiles.json` (bounds, zooms, sources). The folder is git-ignored
  and has a `.gdignore`, so Godot reads the raw files instead of importing them as textures.
* **In the viewer** (`terrain_config.cfg`, `[detail]`): inside the bounds, tiles from z16 down use the 1 m source,
  and meshes go on to z19 (about 1 m between vertices), cut out of the z17 tiles. A detail tile that is missing falls
  back to the AWS tile for that spot, and without the folder the viewer is as before. The HUD shows how many visible
  tiles are 1 m. `--no-detail` switches it off; `--detail-url=` points elsewhere (an `https://` template works too,
  with `bounds` set).
* **Checked**: over downtown the 1 m tiles agree with AWS z15 to a median of 0.5 m (mean +0.45 m, 95 % within 2.3 m),
  so the seam at the edge of the area is small. The DEM is bare earth, so buildings and trees are not in it; buildings
  come from the twin's OSM footprints as before.

![Hills south of downtown Redlands: AWS z15 (top) and 1 m 3DEP (bottom)](figures/godot_1m_terrain.png)

![mini_town from its world folder, no feed: Gazebo's greys and sun shadows (ground here without imagery)](figures/godot_world_no_feed.png)

## Sharp aerial imagery: 0.5 m NAIP tiles

The National Map imagery the viewer streams stops at z16, about 2 m per pixel here, which is what blurs at low,
angled views. Gazebo instead drapes one USGS NAIP photo at 0.6 m (`scripts/fetch_imagery.py`).
`scripts/build_naip_tiles.py` cuts NAIP into the viewer's tile grid, so the Godot ground is as sharp as Gazebo's, and
over the whole 1 m terrain area rather than only the world's square:

```bash
pip install -r requirements-dem.txt                         # pillow, numpy (already there for the 1 m terrain)
python scripts/build_naip_tiles.py                          # the area of godot/dem_tiles, or 3 km around downtown
python scripts/build_naip_tiles.py --radius 1500            # smaller area, fewer requests
python scripts/build_naip_tiles.py --from-world data/worlds/redlands_downtown   # Gazebo's own photo, no network
```

* **Source**: the USGS NAIP image services Gazebo's photo comes from (`USGSNAIPPlus`, then `USGSNAIPImagery`), asked
  for 2048 px Web Mercator blocks (8 x 8 tiles at z18). No account or key. 3 km around downtown is about 2,700 z18
  tiles in about 50 requests, a few minutes. Run it again to resume after a time-out (HTTP 504 happens): blocks on
  disk are skipped. `--from-world` instead resamples a world's `imagery/ground.png` (undoing `--flip-x/--flip-y/
  --rotate`), which covers only the world's ground square.
* **Output**: `godot/naip_tiles/{z}/{x}/{y}.jpg` (256 px) and `tiles.json`. z18 is the photo (about 0.5 m per pixel),
  z17 and z16 are averaged from it. Git-ignored, with a `.gdignore`.
* **In the viewer** (`terrain_config.cfg`, `[imagery_detail]`): inside the bounds, tiles from z16 down are textured
  from these tiles (z19 meshes show a quarter of a z18 tile), and the National Map imagery is used everywhere else and
  wherever a tile is missing. The HUD counts visible tiles with sharp imagery. `--no-imagery-detail` switches it off.
  Textures are filtered anisotropically (16x, `project.godot`), which keeps them sharp at grazing angles.

## Collision

The drawn ground near the camera has collision: each visible tile within `[collision] radius_m` (600 m) of the
camera gets a `StaticBody3D` with a `HeightMapShape3D` that matches its mesh vertices, on physics layer `layer` (1).
Bodies follow the level of detail on screen (1 m cells under a low camera, coarser further out) and are freed with
their tiles. So a `RigidBody3D`, `CharacterBody3D` or `VehicleBody3D` dropped into the scene lands on the terrain,
and `PhysicsDirectSpaceState3D.intersect_ray` gives ground hits. Drones from the twin feed are drawn where the sim
puts them and don't collide. `--no-collision` switches it off.

## Gaussian splats

Splat captures (photogrammetry-style 3D Gaussian Splatting: Postshot, Polycam, Luma, nerfstudio, gsplat, ...) can stand
on the terrain beside the drones and buildings. Rendering is the GDGS plugin (ReconWorldLab, MIT, v3.3.0), vendored in
`godot/addons/gdgs` and enabled in `project.godot`; `godot/scripts/geo_splat.gd` places each splat at a lat/lon.

```bash
python scripts/make_demo_splat.py           # a 60k-gaussian test tree: godot/splats/demo_tree.ply
godot --path godot -- --splat=res://splats/demo_tree.ply@34.0550,-117.1810            # path@lat,lon[,height_m]
```

Or list them in `godot/terrain_config.cfg`:

```ini
[splats]
items=[{"path": "res://splats/demo_tree.ply", "lat": 34.0550, "lon": -117.1810},
       {"path": "res://splats/plaza.ply", "lat": 34.0561, "lon": -117.1822, "up": "colmap", "heading_deg": 35.0, "scale": 1.0}]
```

* **Files**: `.ply`, `.compressed.ply`, `.splat`, `.sog` (v2) and `.glb` with `KHR_gaussian_splatting` (uncompressed).
  Put them under `godot/` and open the project in the editor once, so GDGS imports them: an imported splat loads in
  milliseconds. Other paths are decoded at startup in GDScript, which took 2.6 s for 60k gaussians, so millions take
  minutes. SPZ isn't supported yet; convert it to `.ply` or `.sog` first.
* **Placement**: `anchor` "bottom" (default) stands the splat's lowest point on the ground under its lat/lon, plus
  `height_m`; "center" puts its centre there (GDGS centres every splat on its mean point, so the file's own origin is
  lost). `heading_deg` turns it clockwise seen from above, `scale` scales it. The ground is re-read twice a second, so
  the splat settles as 1 m tiles arrive and follows the terrain when a swarm feed recentres it.
* **Orientation**: GDGS turns every new splat 180 degrees about Z, which suits raw COLMAP-style captures stored y-down.
  `up` "y" (default) skips that turn for y-up files; use `up` "colmap" if a capture shows upside down.
* **Rendering**: GDGS picks its backend at startup: Compute on Forward+ with a compute-capable GPU (the viewer's
  default), else Raster (beta), which also runs on Mobile and Compatibility. Both hide splats correctly behind the
  terrain and buildings. Splats don't collide or cast onto the collision ground; GDGS can bake collision meshes in the
  editor.
* **Not there yet**: streaming splat 3D Tiles (Cesium ion's splat tilesets, with level of detail) or georeferenced
  tiles; each splat is one file loaded whole. Big captures need GPU memory to match.

![A 60k-gaussian test splat on the 1 m ground in downtown Redlands (Raster backend)](figures/godot_splat.png)

## Frames and heights

The protocol (`swarm_sim/cesium/protocol.py`) sends the sim's local frame: x east, y north, z up, metres, z above the
ground at the world origin. Godot uses +X east, +Y up, -Z north, with the terrain's local frame centred on the same
origin lat/lon (Web Mercator scaled to ground metres, exact at the origin; well under 1 % across a city). So a sim
point (x, y, z) is drawn at (x, ground(x, -y) + z, -y): like the CesiumJS page, each drone sits at the terrain height
under it plus its z, so its height above ground is kept on slopes. Until the terrain under a drone has loaded, the
ground at the origin is used, and the drone settles once it arrives. The sim's checks use its flat world; the terrain
is for display.

## Tests

```bash
godot --headless --path godot --import
godot --headless --path godot -s res://tests/run_tests.gd               # 126 offline tests, incl. the frame mapping,
                                                                        # 1 m detail with fallback, collision and splats
godot --headless --path godot -- --swarm=ws://127.0.0.1:8765 --swarm-test=20 --no-imagery
```

`--swarm-test` connects (in replay it also sets the speed to 4x and seeks to mid-run), then prints a JSON report (messages, drones, intent boxes, events, sample positions, terrain origin) and ends with `RESULT PASS` or
`FAIL`. Checked on a Tier A mini_town run, replay (31 drones, seek and speed honoured) and live (`run_twin.py
--cesium --pace 10`). Godot is not in CI.

## Limits

* Buildings are flat-roofed prisms from OSM, at the sim's heights; most OSM buildings have no height tag, so their
  heights are defaults (the lighter grey ones).
* Elevation to z15 (about 16 m between vertices) outside the 1 m area you build with `scripts/build_dem_tiles.py`.
* Imagery uses the USGS service; keep the credit line (`godot/ATTRIBUTION.md`).
* Video recording is only in the CesiumJS page so far. The corridor fill is skipped for polygons with holes
  (their outline is drawn).
* Swapping the open terrain for Cesium 3D Tiles (Battle Road's "3D Tiles for Godot" plugin) is described in
  `godot/README.md`; it needs a Cesium ion account, like the page.
