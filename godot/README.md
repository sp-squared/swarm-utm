# Godot viewer: swarm-utm twin on streamed terrain

A Godot 4 project that streams real elevation tiles around a latitude/longitude
and draws the swarm-utm twin on them: drones, trails, hubs and pads, no-fly
volumes, world bounds, the intent boxes in force, OSM buildings, the twin's
predictions and the GIS layers. It reads the same
WebSocket feed as the CesiumJS viewer, so it works with replays
(`scripts/cesium_view.py`) and live runs (`run_twin.py --cesium`). How to run it
with the twin is in [`docs/godot.md`](../docs/godot.md); this file covers the
terrain side.

Without a twin feed it shows downtown Redlands, California, and keeps trying
to connect (the HUD says "connecting").

- No accounts, sign-ins or API keys. Elevation comes from the public
  AWS Terrain Tiles dataset; optional imagery comes from the USGS National Map.
- Pure GDScript: no plugins, no C++ build.
- Quadtree level of detail: fine tiles near the camera, coarse tiles far away,
  no holes or overlaps while tiles load.
- Meshes are built on worker threads; a disk cache makes the second run fast
  and lets you work offline.

Tested with Godot 4.8 (stable). It uses only core 4.x APIs, so recent 4.x
releases should work too, but only 4.8 was tested.

## Quick start

1. Install Godot 4.8 (standard build, not .NET).
2. Open Godot, choose Import, and pick this folder's `project.godot`.
3. Press Play (F5).

You start about 5 km south of downtown Redlands, 3 km up, looking north.
Tiles appear within a few seconds on a normal connection.

### Controls

| Input | Action |
| --- | --- |
| Hold right mouse, or Tab to toggle | Look around |
| W A S D | Move |
| E / Space, Q / Ctrl | Up, down |
| Shift | 5x faster |
| Mouse wheel | Change speed |
| Esc | Release the mouse |
| K | Orbit the ground point in the middle of the screen (wheel zooms, right mouse turns; a move key or K flies on) |

Speed follows your height above the ground, so crossing the valley from
10 km up is fast and street level is slow. The camera never goes below the
terrain.

## Configuration

Everything lives in `terrain_config.cfg` (plain text, comments inside).
The most useful settings:

| Setting | Default | What it does |
| --- | --- | --- |
| `center_lat`, `center_lon` | 34.0556, -117.1825 | Scene origin (downtown Redlands) |
| `max_zoom` | 15 | Finest elevation level outside the detail area (z15 is about 1 km per tile here) |
| `[detail] url` | `res://dem_tiles/{z}/{x}/{y}.png` | 1 m tiles from `scripts/build_dem_tiles.py`; off when the folder is missing |
| `[detail] mesh_max_zoom` | 19 | Finest mesh inside the detail area (about 1 m between vertices) |
| `[imagery_detail] url` | `res://naip_tiles/{z}/{x}/{y}.jpg` | 0.5 m NAIP tiles from scripts/build_naip_tiles.py, used inside their bounds; off without the folder |
| `[quality] preset` | `""` | `"p51"`: lighter settings for a 4 GB laptop GPU, applied over the values below (see docs/godot.md) |
| `[quality] msaa` | 2 | 3D anti-aliasing: 0, 2, 4 or 8 |
| `[lighting] shadows`, `shadow_distance_m` | true, 2000 | Sun shadows (buildings on the ground) |
| `[lighting] shadow_splits` | 4 | Shadow cascades: 4, 2 or 1 (cheapest) |
| `[collision] enabled`, `radius_m` | true, 600 | Height-map collision on the drawn ground near the camera |
| `[splats] items` | `[]` | Gaussian splats placed by lat/lon (GDGS plugin, see docs/godot.md) |
| `lod_factor` | 2.0 | Higher = more detail and more tiles |
| `mesh_segments` | 64 | Grid cells per tile edge |
| `view_radius_m` | 40000 | How far around the camera to load |
| `vertical_exaggeration` | 1.0 | Stretch heights to read the terrain better |
| `imagery_url` | USGS imagery | Set to `""` for height/slope coloring only |
| `debug_lod_colors` | false | Tint tiles by zoom level |
| `cache_enabled`, `dir` | true, `user://tile_cache` | Disk cache |
| `[swarm] enabled`, `url` | true, `ws://127.0.0.1:8765` | Twin feed (see docs/godot.md) |
| `drone_span_m` | 6.0 | Drawn drone size (0.75 is a real x500) |
| `drone_model` | `res://models/x500.glb` | Drone glTF; `rotor*` / `prop*` nodes spin (docs/godot.md) |
| `drone_labels_max` | 60 | Drone labels shown, nearest the camera first |
| `[swarm] world` | `../data/worlds/redlands_downtown` | World folder whose buildings, hubs and no-fly volumes show without a feed |

Command-line overrides (put them after `--`):

```
godot --path . -- --lat=34.0556 --lon=-117.1825 --max-zoom=14 --lod-factor=2.5 --no-imagery --debug-lod --offline
godot --path . -- --no-detail --no-collision          # AWS tiles only, no collision
godot --path . -- --splat=res://splats/demo_tree.ply@34.0550,-117.1810   # a Gaussian splat on the ground
godot --path . -- --detail-url=C:/tiles/{z}/{x}/{y}.png
godot --path . -- --world=../data/worlds/mini_town     # another world's buildings, no feed
godot --path . -- --no-world --no-imagery-detail --no-shadows
godot --path . -- --preset=p51                         # lighter settings (ThinkPad P51); other flags still override
godot --path . -- --preset=p51 --swarm-bench=200       # frame rate with 200 made-up drones, no twin needed
godot --path . -- --drone-model=C:/models/quad.glb --drone-span=0.75 --drone-labels=20
godot --path . -- --msaa=0 --shadow-splits=1 --splat-backend=Raster
godot --path . --write-movie run.avi -- --swarm --record-from=600 --record-to=900 --record-speed=4   # replay to video
```

`--offline` uses only tiles already in the cache. `--elevation-url=` and
`--imagery-url=` swap tile sources (for example a local tile server).
`--screenshot=/path/shot.png` waits until loading finishes, saves the frame
and quits; add `--camera=x,y,z` and `--look=x,y,z` (local meters) to frame it. The cache lives in Godot's
user data folder (Project > Open User Data Folder), under `tile_cache/`.
Delete that folder to clear it.

If you are behind a proxy, set `https_proxy` in the config (or the
`HTTPS_PROXY` environment variable).

## How it works

```
FlyCamera ──position──► TerrainStreamer (every 0.1 s)
                          │ 1. TileQuadtree: root tiles (z10) within view_radius,
                          │    split while distance < tile size × lod_factor
                          │ 2. request missing tiles, nearest and coarsest first
                          ▼
                        TileFetcher ── disk cache hit? ──► TileCache (user://tile_cache)
                          │ HTTPRequest pool (6 at once), stale requests dropped
                          ▼
                        WorkerThreadPool: decode PNG → heights → mesh arrays + skirts
                          ▼
                        main thread: ArrayMesh + ShaderMaterial (4 per frame), imagery texture when it arrives
```

- **Coordinates** (`geo.gd`, `geo_frame.gd`): Web Mercator tile math.
  The scene uses local meters: +X east, +Y up, -Z north, origin at the
  configured center. Mercator coordinates stay in 64-bit floats; only small
  local offsets go into Godot vectors.
- **Level of detail** (`tile_quadtree.gd`): each zoom level forms a ring
  around the camera, so the tile count stays roughly constant at any height.
- **Display rule** (`terrain_streamer.gd`): a tile is replaced by its four
  children only once all four are loaded; until then the parent stays. This
  avoids both holes and z-fighting overlaps.
- **Heights** (`tile_mesh_builder.gd`): Terrarium decoding
  `h = R*256 + G + B/256 - 32768` (Mapbox/MapTiler "terrain-RGB" is also
  supported). Each tile becomes a 65×65 grid with normals from the height
  field and skirts on all four edges to hide cracks between zoom levels.
- **Ground queries**: `TerrainStreamer.get_height_at(position)` returns the
  terrain height from the finest loaded tile. The camera and benchmark use it.
- **Unloading**: tiles unused for `unload_after_s` seconds are freed, and the
  least recently used tiles go first when more than `max_loaded_tiles` are
  loaded.
- **Shading** (`shaders/terrain.gdshader`): imagery when available, else
  a height ramp with slope darkening.

### Files

```
project.godot, terrain_config.cfg
scenes/main.tscn            Sun, sky, streamer, camera, HUD
scripts/main.gd             Setup and the --benchmark flight
scripts/terrain_streamer.gd Selection, loading, unloading, ground queries
scripts/tile_quadtree.gd    LOD selection
scripts/tile_fetcher.gd     Prioritized downloads
scripts/tile_cache.gd       Disk cache
scripts/tile_mesh_builder.gd Height decoding and mesh building
scripts/geo.gd, geo_frame.gd Web Mercator math and the local frame
scripts/fly_camera.gd, hud.gd
scripts/swarm/swarm_link.gd WebSocket client for the twin feed (swarm_sim/cesium/protocol.py)
scripts/swarm/swarm_view.gd Drones (one MultiMesh), trails, predictions, hubs, no-fly volumes, bounds, intent boxes, replay keys
scripts/swarm/drone_model.gd The x500 model, glTF loading and merging, the prop shader
scripts/swarm/swarm_bench.gd --swarm-bench: frame rate with a made-up swarm
models/x500.glb             Default drone model (written by tools/export_x500.gd)
tools/export_x500.gd        Writes models/x500.glb from drone_model.gd
scripts/swarm/swarm_layers.gd OSM buildings and the GIS layers
scripts/swarm/swarm_timeline.gd Replay timeline: click to seek, jumps to events and losses of separation
scripts/swarm/swarm_recorder.gd Records a replay to video with Movie Maker (--write-movie)
shaders/terrain.gdshader
tests/run_tests.gd          Offline unit tests
```

## Tests and benchmark

```
# Offline unit tests (tile math, decoding, meshes, LOD selection, cache, config and presets, swarm frames,
# 1 m detail with fallback, shared imagery, collision, splat loading and placement). CI runs these.
godot --headless --path . --import
godot --headless --path . -s res://tests/run_tests.gd

# Scripted 60 s flight over Redlands; logs tile counts and timings every second
godot --headless --path . -- --benchmark --duration=60 --report=/tmp/bench.json

# Same flight from the cache only
godot --headless --path . -- --benchmark --offline --no-imagery

# Render one frame (needs a display or a virtual one such as xvfb-run)
godot --path . -- --screenshot=/tmp/redlands.png --camera=-4000,1800,7000 --look=2000,900,-8000
```

`../docs/figures/godot_terrain_redlands.png` is such a frame: south-west of downtown Redlands at
1.8 km, looking north-east across the valley to the San Bernardino
Mountains, with height/slope coloring (no imagery).

The benchmark ends with a `[bench] RESULT PASS` or `FAIL` line and a JSON
report (per-second samples plus a summary). Frame times from a headless run
say nothing about GPU cost; run the benchmark without `--headless` for that.

## Data sources and terms

- **Elevation**: AWS Terrain Tiles, Terrarium PNG, zoom 0 to 15. Over the
  United States it is built mostly from USGS 3DEP. Attribution is required;
  see `ATTRIBUTION.md`. The HUD shows a short credit line.
- **Imagery**: USGS National Map "Imagery Only" tiles, public domain, no key.
  Turn it off with `imagery_url=""`. Optional sharper NAIP tiles (0.5 m) from
  `scripts/build_naip_tiles.py`, also public domain.
- **Buildings**: OpenStreetMap (ODbL), from the world folder or the feed.

Please keep the request rate modest (the default is 6 at once) and keep the
cache on so tiles are fetched once. Do not point the project at tile servers
whose terms forbid this kind of use (for example the OpenStreetMap
community tile servers).

## Known limits

- Outside the 1 m detail area elevation stops at z15 (about 16 m between
  vertices at 64 segments). The 1 m DEM is bare earth: buildings and trees
  are removed, so they come from the twin's OSM footprints.
- One local scale (cos of the center latitude) for the whole scene: exact
  at the center, under 0.5% off across 40 km. Fine for a city; not for a
  state.
- Imagery stops at z16 (about 2 m per pixel) outside the NAIP tile area;
  finer tiles reuse part of their z16 imagery tile.
- Collision covers the drawn level of detail, so far from the camera it is
  as coarse as the mesh. Drones in the twin feed don't collide: their
  positions come from the sim.
- The disk cache has no size limit.
- Desktop only so far. Web export would need a CORS-friendly tile host.

## Swapping in 3D Tiles later (Battle Road "3D Tiles for Godot")

When you want Cesium-quality terrain, photogrammetry or buildings, the
Battle Road Labs plugin (Apache 2.0, GDExtension) can replace this
streamer. Its README describes this setup:

1. Build or download the plugin. On Linux it is built from source with
   SCons (it needs `libcurl4-openssl-dev`); Windows and Apple Silicon macOS
   are supported as development platforms. Web and Android are not yet.
2. Copy its `godot3dtiles/addons/cesium_godot/` folder into this project's
   `addons/`, then enable "cesium_godot" in Project Settings > Plugins.
3. Use the Cesium ion panel to connect your Cesium ion account and add a
   tileset (for example Cesium World Terrain with imagery), or add a blank
   tileset and give it your own asset ID or a 3D Tiles URL.
4. Add the panel's dynamic camera. It links the tilesets and the
   `CesiumGeoreference` node for you.
5. Set the georeference origin to the same lat/lon as `terrain_config.cfg`
   (34.0556, -117.1825), so anything you place in local meters lines up.
6. Disable or delete the `TerrainStreamer` node (or keep it as a fallback
   when there is no network or no ion token).

Notes: Cesium ion needs an account and a token, and some content (for
example Google Photorealistic 3D Tiles) has its own terms or costs. The
plugin's frame is ECEF/georeferenced, while this project uses a flat local
frame, so convert positions through the georeference rather than reusing
this project's `GeoFrame` math. These steps come from the plugin's README;
they were not tried as part of this starter.

## Next steps for Digital Twin 2.0

1. **Local high-resolution terrain**: done. `python scripts/build_dem_tiles.py`
   (repo root) writes 1 m 3DEP tiles for Redlands to `dem_tiles/`, and the
   viewer uses them automatically (see `docs/godot.md`).
2. **Bring in Digital Twin 1.0 content**: place buildings, roads and points
   of interest with `GeoFrame.lonlat_to_local()` and
   `TerrainStreamer.get_height_at()` to sit them on the ground.
3. **Collision and interaction**: done for the ground (`[collision]`); add
   CharacterBody3D or VehicleBody3D on top.
