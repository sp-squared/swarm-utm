"""Download an OpenStreetMap extract for a bounding box from public Overpass mirrors.

Run from the repo root with the venv active:
    python fetch_osm.py

Tries each mirror in turn, with a descriptive User-Agent, and saves OSM XML to data/osm/redlands_downtown.osm.
Uses the same Overpass query as the repo's scripts/osm_to_world.py --fetch (swarm_sim.osm.OVERPASS_QUERY).
"""
import argparse
import sys
import time
from pathlib import Path

import requests

sys.path.insert(0, str(Path(__file__).resolve().parent))
from swarm_sim.osm import OVERPASS_QUERY  # noqa: E402

MIRRORS = [
    "https://overpass.private.coffee/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
]
UA = "swarm-utm-gis-class-project/1.0 (student project, CSUSB)"

ap = argparse.ArgumentParser()
ap.add_argument("--bbox", nargs=4, type=float, metavar=("S", "W", "N", "E"),
                default=[34.0550340, -117.1888660, 34.0609270, -117.1761420])
ap.add_argument("--out", type=Path, default=Path("data/osm/redlands_downtown.osm"))
ap.add_argument("--url", action="append", help="extra Overpass endpoint to try first (repeatable)")
args = ap.parse_args()

s, w, n, e = args.bbox
query = OVERPASS_QUERY.format(s=s, w=w, n=n, e=e)
args.out.parent.mkdir(parents=True, exist_ok=True)

for url in (args.url or []) + MIRRORS:
    try:
        r = requests.post(url, data={"data": query}, timeout=180, headers={"User-Agent": UA})
    except requests.RequestException as ex:
        print(f"{url}: failed ({ex.__class__.__name__}: {ex})")
        continue
    head = r.text[:100].replace("\n", " ")
    print(f"{url}: HTTP {r.status_code}, {len(r.text)} bytes, starts: {head!r}")
    if r.status_code != 200 or "<osm" not in r.text:
        time.sleep(2)
        continue
    xml = r.text
    if "<bounds" not in xml:  # Overpass omits <bounds>; add it so the world origin is the bbox centre
        j = xml.find(">", xml.find("<osm"))
        xml = (xml[:j + 1] + f'\n <bounds minlat="{s}" minlon="{w}" maxlat="{n}" maxlon="{e}"/>' + xml[j + 1:])
    args.out.write_text(xml, encoding="utf-8")
    print(f"saved {args.out} ({args.out.stat().st_size / 1e6:.2f} MB) from {url}")
    break
else:
    sys.exit("All mirrors failed. Export the box by hand from openstreetmap.org (Export > Manually select a "
             "different area) and save it as " + str(args.out))
