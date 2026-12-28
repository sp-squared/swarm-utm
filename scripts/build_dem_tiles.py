"""Build street-level Terrarium elevation tiles for the Godot viewer from USGS 3DEP 1 m DEMs (or your own GeoTIFFs).

    pip install -r requirements-dem.txt
    python scripts/build_dem_tiles.py                                   # downtown Redlands, 3 km around, z16-z17
    python scripts/build_dem_tiles.py --radius 5000 --zooms 16 17 18
    python scripts/build_dem_tiles.py --lat 34.06 --lon -117.18 --dem my_dem1.tif my_dem2.tif --out godot/dem_tiles

The Redlands preset reads the public USGS 1 m DEMs (CA SoCal Wildfires B1 2018 lidar) straight from the USGS bucket by
range requests, so only the area you ask for is downloaded (about 30-60 MB for 3 km around). No account or key.

Output: <out>/{z}/{x}/{y}.png (256 px Terrarium, the AWS Terrain Tiles encoding) and <out>/tiles.json (bounds and
zooms). The default <out>, godot/dem_tiles, is what godot/terrain_config.cfg [detail] points at, is git-ignored and
has a .gdignore so Godot does not import thousands of PNGs. z17 is about 1 m per pixel at this latitude; the viewer
cuts finer meshes (to z19, about 1 m between vertices) out of the z17 tiles, so z18 is rarely worth its 4x tiles.

Elsewhere in the US: find the 1 m tiles for your area in the USGS National Map downloader (3DEP 1 m DEM) or the bucket
listing under StagedProducts/Elevation/1m/Projects/, and pass their URLs or files with --dem. All DEMs must share one
CRS (3DEP 1 m tiles in one UTM zone do).
"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim import demtiles as D  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--lat", type=float, default=D.REDLANDS_CENTER[0], help="centre latitude (default: downtown Redlands)")
ap.add_argument("--lon", type=float, default=D.REDLANDS_CENTER[1], help="centre longitude")
ap.add_argument("--radius", type=float, default=3000.0, help="half width of the area in ground metres (default 3000)")
ap.add_argument("--bbox", type=float, nargs=4, metavar=("W", "S", "E", "N"), help="area in degrees instead of --lat/--lon/--radius")
ap.add_argument("--zooms", type=int, nargs="+", default=[16, 17], help="zoom levels to write (default 16 17)")
ap.add_argument("--dem", nargs="+", help="DEM GeoTIFF paths or https URLs (default: the USGS 1 m tiles over Redlands)")
ap.add_argument("--out", type=Path, default=ROOT / "godot/dem_tiles", help="output folder (default godot/dem_tiles)")
ap.add_argument("--min-valid", type=float, default=0.98,
                help="skip tiles with less than this share of pixels covered by the DEMs (default 0.98); the viewer "
                "uses its base terrain there")
ap.add_argument("--attribution", default="Elevation: USGS 3D Elevation Program (3DEP) 1 m DEM, public domain")
args = ap.parse_args()

zooms = sorted(set(args.zooms))
if zooms[0] < 10 or zooms[-1] > 20:
    sys.exit("zooms must be between 10 and 20")
req = tuple(args.bbox) if args.bbox else D.bbox_around(args.lat, args.lon, args.radius)
# Every zoom covers the coarsest zoom's tiles exactly, so each tile has all four children.
extent = D.tile_extent(D.shrink(req), zooms[0])
tiling = D.shrink(extent)
srcs = args.dem or D.REDLANDS_1M
print(f"area {extent[0]:.5f},{extent[1]:.5f} .. {extent[2]:.5f},{extent[3]:.5f}  zooms {zooms}  "
      f"({D.ground_metres_per_pixel(zooms[-1], (extent[1] + extent[3]) / 2):.2f} m per pixel at z{zooms[-1]})")

t0 = time.time()
print(f"reading {len(srcs)} DEM(s) ...")
mosaic = D.DemMosaic.read(srcs, extent)
cells = sum(g.data.size for g in mosaic.grids)
print(f"  {len(mosaic.sources)} cover the area, {cells / 1e6:.1f} M cells, {time.time() - t0:.0f} s")

args.out.mkdir(parents=True, exist_ok=True)
(args.out / ".gdignore").touch()  # Godot must not import these PNGs as textures; the viewer reads the raw files
rep = D.build_pyramid(mosaic.sample_lonlat, tiling, zooms, args.out, min_valid=args.min_valid, log=print)
meta = D.write_metadata(args.out, extent, zooms, mosaic.sources, rep, args.attribution)
print(f"wrote {rep.written} tiles {rep.by_zoom}, skipped {rep.skipped_partial} not covered, "
      f"heights {rep.h_min:.1f}..{rep.h_max:.1f} m, {time.time() - t0:.0f} s total\n{meta}")
if rep.written == 0:
    sys.exit("no tiles written: the DEMs do not cover this area")
if args.out.resolve() != (ROOT / "godot/dem_tiles").resolve():
    print("Point the viewer at it: godot/terrain_config.cfg [detail] url=\"<that folder>/{z}/{x}/{y}.png\"")
