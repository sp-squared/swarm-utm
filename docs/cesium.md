# CesiumJS viewer (Google Photorealistic 3D Tiles + Cesium OSM Buildings)

A browser view of a twin run: the drones move through photorealistic surroundings while the simulator, scheduler
and PX4 run as before. Display only, like the Gazebo viewer: nothing in the twin reads from it.

```
twin run (runs_twin/<run>)  ->  scripts/cesium_view.py  --WebSocket-->  CesiumJS page (index.html, app.js)
live twin (run_twin.py --cesium) ------------------------^                 Google tiles / OSM Buildings via ion
```

## Run it (replay, on the host, no Docker)

```powershell
pip install -r requirements-cesium.txt
$env:CESIUM_ION_TOKEN = "<your token>"          # https://ion.cesium.com/tokens
python scripts/cesium_view.py runs_twin/redlands_downtown_px4gz_s1_x1_rl1 --open
```

The timeline starts at t = 0 s by default (`--start S` changes it, `--first-flight` starts at the first logged sample):
until a drone's own data begins it is drawn on its first logged position, its pad, at rest. The twin only logs a drone
from its takeoff, so the first flight begins a minute or so in, and the pad display before a drone's spawn is for
context, not a measurement.

The page is on `http://127.0.0.1:8080` and the WebSocket on port 8765. Each browser tab has its own play / pause /
seek / speed. Cameras: free, overview, chase, and a drone view (looking along the heading of the selected drone).
The token is read from the environment and given only to the page through `/config.json`; the server binds to
127.0.0.1 unless you pass `--host 0.0.0.0`, which also exposes the token to your network.

In ion, make sure your account has the two assets in "My Assets" (Asset Depot): Google Photorealistic 3D Tiles and
Cesium OSM Buildings. The page reports a failed layer in its message box. A Google Maps API key
(`GOOGLE_MAPS_API_KEY`) can be used for the Google tiles instead of ion.

## Live (PX4 or Tier A running now)

`run_twin.py ... --cesium` serves the same page and a WebSocket from the twin's process (about 2 s behind the newest
data, so the 1 Hz estimates interpolate; where the plant gives true positions, as PX4 and Tier A do, those are drawn).
PX4 runs in Docker, so publish the ports and let the server listen on all interfaces; `websockets` is not in the
images, so install it in the container (no rebuild):

```powershell
docker compose -f docker/compose.yaml run --rm -p 8080:8080 -p 8765:8765 -e CESIUM_ION_TOKEN=$env:CESIUM_ION_TOKEN px4gz `
  bash -c "pip install -q websockets && python3 scripts/run_twin.py --world data/worlds/redlands_downtown --plant px4gz --missions 3 --verified --cesium --cesium-host 0.0.0.0 --tag live"
```

## Record video (page, "Record")

Frame by frame on the replay clock, so the result does not depend on how fast your GPU renders: for each frame the
page pauses the clock, seeks to the time, waits for the tiles to finish loading, grabs the canvas and uploads the
PNG to the local server. At the end the server makes an MP4 with `ffmpeg` if it is on your PATH; otherwise the PNG
frames are kept (encode them yourself: `ffmpeg -framerate 15 -i frame_%05d.png -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -c:v libx264 -pix_fmt yuv420p out.mp4`).

* Files go to `<run>/cesium_rec/rec_<date>_<time>/` (`--rec-dir` to change it, `--rec-dir off` to disable). Uploads
  need a per-run key that only your own page can read, and the server accepts only PNGs into that folder.
* **Load tiles first.** With a moving camera (chase, drone) every frame needs new tiles, and waiting for them is
  most of the time. "Load tiles along the path first" runs the camera over the clip once without capturing (a frame
  every 2 sim seconds) so the tiles are in the browser's cache; the recording pass is then much faster. A still
  camera (overview) needs no new tiles at all. Judge the speed after ten frames, not two: the first frames carry
  the start-up cost.
* **If it is slow:** the message box shows the time per frame and how much of it is waiting for tiles. Mostly
  waiting: lower the "tile wait" (the longest the page waits per frame, default 6 s), use the low Quality setting, or
  keep the camera still (chase and drone cameras move into new tiles every frame). Mostly encoding or uploading: pick
  jpg (several times faster than png) and 1280x720. Fewer frames also help: 8 fps at 2x sim speed.
* Choose from / to (sim seconds), fps, the sim speed per video second, and a size (1280x720 and 1920x1080 are set by
  resizing the 3D view while recording; the "window" option uses your window). Frames are exactly one tile-load
  apart, so a 60 s flight at 15 fps takes minutes, mostly waiting for tiles. Use the chase, drone or overview camera
  before you start; the camera follows the drone exactly (no smoothing) during a recording.
* "Burn in credits and time" draws the credit line (Google, Cesium, OpenStreetMap contributors) and `t = ... s` onto
  each frame. The page's own credit overlay is not part of the canvas, so without this the video would carry no credit.
  Keep it on for anything you share, and read the terms noted below.

## GIS results on the city (`--gis`)

```powershell
python scripts/cesium_view.py runs_twin/<run> --gis gis/<tier-a run A>/<A>.gpkg gis/<tier-a run B>/<B>.gpkg
```

Reads the GeoPackages from `scripts/gis_workflow.py`, converts them to the sim's local frame and sends them once. In
the page's GIS panel pick a run (the unmanaged and managed runs, say) and switch on any of:

* **50 m cells**, by loss of separation (all / en-route / terminal), traffic, ground delay or the Gi* hot spots,
  draped over the buildings and ground; one-hue ramp, with the range in the legend.
* **Building exposure**: footprints extruded to the sim's height, shaded by the number of flights within 50 m.
* **LoS events**: points (amber terminal, magenta en-route; bigger = closer), optionally only those up to the current time.
* The 20 m **corridor footprint** and the 40 / 100 / 250 m **hub buffers**.

The GIS runs and the replayed twin run are different runs (Tier A with 172 requests, against a few PX4 flights), so
the layers show the study's results, not the events of the flights you are watching. Use "up to now" only when the
GIS run is the run being replayed. The layers use the sim's OSM geometry and heights, so a footprint that does not
match Google's mesh is a difference between OSM and the photographed city, not a bug.

## What you see, and what it is not

* Drones are boxes (size set on the page) with a trail, a label and a colour for conformance. Optional: the intent
  boxes in force (blue certified, orange not) and the twin's +10 / 30 / 60 s predictions.
* **Heights.** The sim has a flat world: z is metres above the ground. The page samples Cesium World Terrain on a
  25 m grid and puts each drone at the ground height under it plus z, so altitude above ground is kept on the
  slope. Google's mesh and World Terrain differ by a few metres: use "Align ground to tiles" (it uses the first hub)
  or the ground offset, and check by eye.
* **Buildings.** Google's mesh has real roof shapes. Cesium OSM Buildings is built from the same OSM data as the
  sim, so where OSM has no height tag (384 of 387 buildings in the Redlands extract) its heights are defaults, too:
  it is not more exact than the sim. The "photorealistic + OSM outline" layer draws OSM buildings over the mesh so
  you can see where they differ.
* The sim's clearance and separation checks use the OSM geometry only. Do not extract heights or geometry from the
  Google tiles for the simulation or for the GIS analysis: the Google Map Tiles terms restrict that.

## Terms and credit

Keep the credit line the viewer shows (Google, Cesium, OpenStreetMap contributors; do not hide it). Google
Photorealistic 3D Tiles and Cesium ion have their own terms, quotas and pricing, which I have not checked for your
account: read them before sharing recordings or a public page. Do not cache or download the tiles.

## Speed on a small GPU

The Quality menu sets the resolution scale and tile detail (low: 0.6 x, screen-space error 32). Close other
GPU-heavy windows, and use the chase or overview camera in the "low" setting first; the photorealistic tiles are
the costly part, the drones and boxes are not.

## Drone model

Drones are drawn as a small quadrotor (body, crossed arms, motors, translucent rotors, skids, an orange nose marker),
built in the page as a glTF, green while conforming and red when not. "Drone span" is the rotor-tip-to-rotor-tip width
in metres: 6 m (the default) is easy to see from a distance, 0.75 m is a real x500. Untick "drone model" for the old
flat box. If the nose does not point along the direction of travel, open the page with `?noseyaw=90` (or 180, -90).

The rotors spin (neighbours in opposite directions) and the drone tilts. For PX4 runs the tilt is the autopilot's own
attitude, logged with each telemetry sample (`lean`: the unit thrust direction in ENU), so a vehicle leaning into a steady
wind shows it even when its position tracking is perfect. Runs without it (Tier A) lean with the acceleration implied by
the velocity changes. Untick "tilt with thrust" to keep the drone level. If the rotors do not turn about the vertical
axis, open the page with `?spinaxis=x` or `?spinaxis=z`.

