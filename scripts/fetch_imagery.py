"""Texture a world's ground with aerial imagery (USGS NAIP, public domain) so Gazebo shows the real streets.

    python scripts/fetch_imagery.py --world data/worlds/redlands_downtown
    python scripts/fetch_imagery.py --world data/worlds/redlands_downtown --size-px 4096
    python scripts/fetch_imagery.py --world data/worlds/redlands_downtown --image my_square_photo.png
    python scripts/fetch_imagery.py --world data/worlds/redlands_downtown --remove

Needs internet (not Docker): the photo covers exactly the world's ground square (`swarm_sim.osm.ground_extent`),
north up. Writes imagery/ground.png, imagery/imagery.json (source, bbox, attribution) and imagery/check.png (the
OSM buildings and roads drawn over the photo: if they do not sit on the buildings and streets, the photo is
misregistered) into the world folder. `gz_view.py` and the PX4 world pick the photo up automatically afterwards
(they write their textured world inside the container, where the photo's path is valid).
If the photo looks mirrored or rotated in Gazebo, run again with --flip-x / --flip-y / --rotate (a first
frame check is in docs/visualization.md). The aerial photo is NOT used by any simulation, only for drawing.
"""
import argparse
import datetime as dt
import io
import json
import sys
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from PIL import Image  # noqa: E402

from swarm_sim.osm import Airspace, LocalFrame, ground_extent  # noqa: E402

SERVICES = ["USGSNAIPPlus", "USGSNAIPImagery"]
BASE = "https://imagery.nationalmap.gov/arcgis/rest/services/{svc}/ImageServer/exportImage"
ATTRIBUTION = "Imagery: USGS National Agriculture Imagery Program (NAIP), public domain."


def ground_bbox(air: Airspace) -> tuple[float, float, float, float]:
    """(west, south, east, north) in degrees of the ground square."""
    cx, cy, size = ground_extent(air)
    fr = LocalFrame(air.origin["lat"], air.origin["lon"])
    s, w = fr.to_latlon(cx - size / 2, cy - size / 2)
    n, e = fr.to_latlon(cx + size / 2, cy + size / 2)
    return float(w), float(s), float(e), float(n)


def download(bbox, px: int, service: str) -> Image.Image:
    w, s, e, n = bbox
    q = {"bbox": f"{w:.8f},{s:.8f},{e:.8f},{n:.8f}", "bboxSR": 4326, "imageSR": 4326, "size": f"{px},{px}",
         "format": "png", "interpolation": "RSP_BilinearInterpolation", "f": "image"}
    url = BASE.format(svc=service) + "?" + urllib.parse.urlencode(q)
    req = urllib.request.Request(url, headers={"User-Agent": "swarm-utm imagery fetch (research/teaching)"})
    with urllib.request.urlopen(req, timeout=120) as r:
        data = r.read()
    try:
        return Image.open(io.BytesIO(data)).convert("RGB")
    except Exception as err:  # noqa: BLE001
        raise RuntimeError(f"{service}: reply is not an image ({data[:200]!r})") from err


def check_figure(air: Airspace, img: Image.Image, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cx, cy, size = ground_extent(air)
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(img, extent=(cx - size / 2, cx + size / 2, cy - size / 2, cy + size / 2), origin="upper")
    for b in air.buildings:
        xs, ys = zip(*b.polygon)
        ax.plot(xs, ys, color="#ff3030", lw=0.8)
    for r in air.roads:
        xs, ys = zip(*r.line)
        ax.plot(xs, ys, color="#ffd400", lw=0.6)
    for h in air.hubs:
        ax.plot(h.x, h.y, "c^", ms=9)
    ax.set_aspect("equal")
    ax.set_title("imagery check: red = OSM buildings, yellow = roads (north up). They should sit on the photo.")
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", type=Path, required=True, help="data/worlds/<name>")
    ap.add_argument("--size-px", type=int, default=2048, help="photo side in pixels (NAIP is 0.6-1 m/px; max 4096)")
    ap.add_argument("--service", choices=SERVICES, help="USGS image service (default: try each)")
    ap.add_argument("--image", type=Path, help="use this square, north-up photo of the ground square instead")
    ap.add_argument("--flip-x", action="store_true")
    ap.add_argument("--flip-y", action="store_true")
    ap.add_argument("--rotate", type=int, choices=[0, 90, 180, 270], default=0, help="degrees, counter-clockwise")
    ap.add_argument("--remove", action="store_true", help="go back to the plain green ground")
    args = ap.parse_args()

    wd = args.world
    air = Airspace.load(wd / "airspace.json")
    idir = wd / "imagery"
    if args.remove:
        (idir / "ground.png").unlink(missing_ok=True)
        print("imagery removed: the plain green ground is used again")
        return
    bbox = ground_bbox(air)
    idir.mkdir(parents=True, exist_ok=True)
    if args.image:
        img = Image.open(args.image).convert("RGB").resize((args.size_px, args.size_px), Image.LANCZOS)
        source = f"file {args.image.name}"
        attribution = "Imagery: supplied by the user; check its licence before sharing."
    else:
        img, err, attribution = None, None, ATTRIBUTION
        for svc in ([args.service] if args.service else SERVICES):
            try:
                img = download(bbox, args.size_px, svc)
                source = f"USGS {svc} exportImage"
                break
            except (urllib.error.URLError, RuntimeError, TimeoutError) as e:
                err = e
                print(f"  {svc}: {e}")
        if img is None:
            sys.exit(f"could not download imagery ({err}). Try again later, or pass --image with a photo of the "
                     f"square W{bbox[0]:.6f} S{bbox[1]:.6f} E{bbox[2]:.6f} N{bbox[3]:.6f}.")
    check_figure(air, img, idir / "check.png")       # registration is judged before any flip / rotation
    if args.flip_x:
        img = img.transpose(Image.FLIP_LEFT_RIGHT)
    if args.flip_y:
        img = img.transpose(Image.FLIP_TOP_BOTTOM)
    if args.rotate:
        img = img.rotate(args.rotate, expand=True)
    img.save(idir / "ground.png")
    (idir / "imagery.json").write_text(json.dumps({
        "source": source, "attribution": attribution, "retrieved": dt.date.today().isoformat(),
        "bbox_wsen_deg": bbox, "size_px": args.size_px, "ground_extent_m": ground_extent(air),
        "flip_x": args.flip_x, "flip_y": args.flip_y, "rotate": args.rotate}, indent=1))
    print(f"-> {idir / 'ground.png'}  ({args.size_px} px, {source})\n-> {idir / 'check.png'}  (open it: buildings "
          f"should sit on the photo)\n{attribution}")


if __name__ == "__main__":
    main()
