"""Show a twin run (or a live twin) in CesiumJS: drone poses over a WebSocket, Google Photorealistic 3D Tiles and
Cesium OSM Buildings in the browser. Display only; nothing here feeds back into the twin.

    pip install -r requirements-cesium.txt
    set CESIUM_ION_TOKEN=...            (PowerShell: $env:CESIUM_ION_TOKEN = "...")
    python scripts/cesium_view.py runs_twin/<run>            # replay; open the printed http://127.0.0.1:8080
    python scripts/cesium_view.py runs_twin/<run> --rate 2 --open
    python scripts/cesium_view.py runs_twin/<run> --gis gis/<tier-a run>/<tier-a run>.gpkg    # study results on the city
    # the page's Record button writes PNG frames (and an MP4 if ffmpeg is installed) to <run>/cesium_rec/

Live (the twin runs elsewhere): run_twin.py ... --cesium serves the same page and WebSocket from the twin's process.
See docs/cesium.md for tokens, terms, Docker ports and tuning.
"""
import argparse
import asyncio
import os
import sys
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.cesium.server import serve_replay, start_page_server  # noqa: E402
from swarm_sim.viz.scene import Scene  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("run", type=Path, help="twin run directory (runs_twin/<run>)")
ap.add_argument("--world-dir", type=Path, default=ROOT / "data/worlds")
ap.add_argument("--host", default="127.0.0.1", help="bind address; 0.0.0.0 exposes the page and your ion token to the network")
ap.add_argument("--http-port", type=int, default=8080)
ap.add_argument("--ws-port", type=int, default=8765)
ap.add_argument("--fps", type=float, default=20.0, help="frames per wall second sent to the browser")
ap.add_argument("--rate", type=float, default=1.0, help="initial replay speed, x sim time")
ap.add_argument("--gis", type=Path, nargs="+", metavar="GPKG",
                help="GIS results to draw (gis/<tier-a run>/<run>.gpkg from scripts/gis_workflow.py); several: choose in the page")
ap.add_argument("--rec-dir", type=Path, help="where the page's Record button writes frames and the MP4 "
                "(default: <run>/cesium_rec; 'off' = no recording)")
ap.add_argument("--start", type=float, default=0.0, metavar="S",
                help="timeline start in sim seconds (default 0: drones wait on their pads until their own takeoff)")
ap.add_argument("--first-flight", action="store_true", help="start the timeline at the first logged sample instead of --start")
ap.add_argument("--open", action="store_true", help="open the page in the default browser")
args = ap.parse_args()

if not os.environ.get("CESIUM_ION_TOKEN"):
    print("WARNING: CESIUM_ION_TOKEN is not set: the page will load but no tiles or terrain (https://ion.cesium.com/tokens)")
scene = Scene.from_run(args.run, args.world_dir)
t0, t1 = scene.span()
layers = []
if args.gis:
    from swarm_sim.cesium.gislayers import load_layers
    for g in args.gis:
        layers.append(load_layers(g, scene.air))
        print(f"GIS layers {g.name}: {layers[-1]['counts']}")
rec_dir = None if str(args.rec_dir) == "off" else (args.rec_dir or args.run / "cesium_rec")
srv = start_page_server(args.host, args.http_port, args.ws_port, rec_dir)
url = f"http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.http_port}"
print(f"{args.run.name}: t = {t0:.0f}..{t1:.0f} s, world {scene.air.name if scene.air else '?'}\n"
      f"page {url}   websocket ws://{args.host}:{args.ws_port}   (Ctrl+C to stop)")
if args.open:
    webbrowser.open(url)
try:
    asyncio.run(serve_replay(scene, args.host, args.ws_port, args.fps, args.rate, layers=layers,
                             t_start=None if args.first_flight else args.start))
except KeyboardInterrupt:
    pass
finally:
    srv.shutdown()
