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
