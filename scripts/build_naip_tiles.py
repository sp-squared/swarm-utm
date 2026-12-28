"""Build sharp aerial imagery tiles for the Godot viewer from USGS NAIP (0.6 m, public domain), or from a world's photo.

    pip install -r requirements-dem.txt
    python scripts/build_naip_tiles.py                       # the area of godot/dem_tiles (or 3 km around downtown)
    python scripts/build_naip_tiles.py --radius 1500         # a smaller area, fewer requests
    python scripts/build_naip_tiles.py --from-world data/worlds/redlands_downtown   # the photo Gazebo shows, offline

Default source: the USGS NAIP image services (USGSNAIPPlus, then USGSNAIPImagery), the same ones
scripts/fetch_imagery.py uses for Gazebo. No account or key. It asks for 2048 px Web Mercator blocks (8 x 8 tiles at
z18), so 3 km around takes about 50 requests and a few minutes. Run it again to resume: blocks already on disk are
skipped. If the service times out (HTTP 504), wait a minute and run it again.

--from-world: cuts a world's imagery/ground.png (from scripts/fetch_imagery.py) into tiles instead, with no network.
It only covers the world's ground square, so the viewer uses its base imagery around it.

Output: <out>/{z}/{x}/{y}.jpg (256 px) and <out>/tiles.json (bounds, zooms). The default <out>, godot/naip_tiles, is
what godot/terrain_config.cfg [imagery_detail] points at, is git-ignored and has a .gdignore so Godot does not import
thousands of JPEGs. z18 is about 0.5 m per pixel at this latitude; z16 and z17 are averaged from it, so the viewer
switches to the sharp tiles smoothly as you descend.
"""
import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim import demtiles as D  # noqa: E402
from swarm_sim import imagerytiles as I  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--lat", type=float, default=D.REDLANDS_CENTER[0], help="centre latitude (default: downtown Redlands)")
ap.add_argument("--lon", type=float, default=D.REDLANDS_CENTER[1], help="centre longitude")
ap.add_argument("--radius", type=float, help="half width of the area in ground metres (default: the area of "
                "godot/dem_tiles/tiles.json if you built it, else 3000)")
ap.add_argument("--bbox", type=float, nargs=4, metavar=("W", "S", "E", "N"), help="area in degrees instead")
ap.add_argument("--zoom", type=int, default=18, help="finest zoom, downloaded or resampled (default 18, ~0.5 m/px)")
ap.add_argument("--min-zoom", type=int, default=16, help="coarsest zoom, averaged from the finest (default 16)")
ap.add_argument("--from-world", type=Path, help="use data/worlds/<name>/imagery/ground.png instead of the service")
ap.add_argument("--service", choices=I.SERVICES, help="USGS image service (default: try each in turn)")
ap.add_argument("--block", type=int, default=8, help="tiles per side in one request (default 8 = 2048 px)")
ap.add_argument("--out", type=Path, default=ROOT / "godot/naip_tiles", help="output folder (default godot/naip_tiles)")
ap.add_argument("--quality", type=int, default=88, help="JPEG quality (default 88)")
ap.add_argument("--no-resume", action="store_true", help="download blocks again even if their tiles exist")
args = ap.parse_args()

if not 10 <= args.min_zoom <= args.zoom <= 20:
    sys.exit("zooms must satisfy 10 <= --min-zoom <= --zoom <= 20")
if not 1 <= args.block <= 16:
    sys.exit("--block must be 1..16 (16 = 4096 px, the most the USGS services return)")

dem_meta = ROOT / "godot/dem_tiles/tiles.json"
photo = None
if args.from_world:
    photo = I.PhotoSampler.from_world(args.from_world)
    area = tuple(args.bbox) if args.bbox else photo.bbox()
    source = f"world photo {args.from_world.name}/imagery/ground.png"
    src_meta = json.loads((args.from_world / "imagery" / "imagery.json").read_text())
    attribution = src_meta.get("attribution", I.ATTRIBUTION)
elif args.bbox:
    area = tuple(args.bbox)
elif args.radius is None and dem_meta.exists():
    area = tuple(json.loads(dem_meta.read_text())["bounds"])
    print(f"area from {dem_meta.relative_to(ROOT)} (the 1 m terrain), use --radius or --bbox for another")
else:
    area = D.bbox_around(args.lat, args.lon, args.radius or 3000.0)
if not args.from_world:
    source = "USGS " + (args.service or "/".join(I.SERVICES)) + " exportImage"
    attribution = I.ATTRIBUTION

zooms = list(range(args.min_zoom, args.zoom + 1))
# Snap the area out to whole tiles of the coarsest zoom, so every parent has its four children.
if photo is None:
    area = D.shrink(D.tile_extent(D.shrink(area), args.min_zoom))
mid_lat = (area[1] + area[3]) / 2
n = I.tile_count(area, args.zoom)
print(f"area {area[0]:.5f},{area[1]:.5f} .. {area[2]:.5f},{area[3]:.5f}  zooms {zooms[0]}-{zooms[-1]}  "
      f"{n} tiles at z{args.zoom} ({D.ground_metres_per_pixel(args.zoom, mid_lat):.2f} m per pixel)")

args.out.mkdir(parents=True, exist_ok=True)
(args.out / ".gdignore").touch()  # Godot must not import these JPEGs; the viewer reads the raw files
t0 = time.time()
if photo is not None:
    rep = I.build_from_photo(photo, args.zoom, args.out, bbox=area, quality=args.quality)
else:
    per = args.block
    print(f"downloading {len(I.blocks(D.tiles_in_bbox(area, args.zoom), per))} blocks of {per * 256} px ...")
    rep = I.build_from_service(area, args.zoom, args.out, per=per,
                               services=[args.service] if args.service else I.SERVICES,
                               resume=not args.no_resume, quality=args.quality)
parents = I.build_parents(args.out, args.zoom, args.min_zoom, quality=args.quality)
meta = I.write_metadata(args.out, zooms, source, attribution)
m = json.loads(meta.read_text())
print(f"z{args.zoom}: wrote {rep.written}, kept {rep.kept} from before, skipped {rep.skipped} without imagery; "
      f"coarser zooms {parents.by_zoom}; {time.time() - t0:.0f} s\n{meta}  ({m['tiles']} tiles in all)")
if rep.failed_blocks:
    print(f"{len(rep.failed_blocks)} block(s) failed; run the same command again to fetch only those:")
    for line in rep.failed_blocks[:5]:
        print("  " + line)
if not m["tiles"]:
    sys.exit("no tiles written: the source has no imagery for this area")
if args.out.resolve() != (ROOT / "godot/naip_tiles").resolve():
    print("Point the viewer at it: godot/terrain_config.cfg [imagery_detail] url=\"<that folder>/{z}/{x}/{y}.jpg\"")
