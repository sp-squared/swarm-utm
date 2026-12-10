"""Suggest two landing-hub sites for an extracted world: open ground far from buildings and no-fly zones.

    python scripts/suggest_hubs.py --world data/worlds/riverside_downtown
    python scripts/suggest_hubs.py --world data/worlds/riverside_downtown --write configs/hubs_riverside_downtown.yaml

Scans a grid over the extract and keeps points at least --clear m from every building and --nofly m from every
no-fly zone, then proposes one hub on the west side and one on the east side (the most open point near the
middle of each side). The suggestion is a starting point: it only knows buildings and no-fly zones, not whether
the spot is a parking lot, a park or a private yard. Check the picture it writes (hub_candidates.png next to the
world) and edit the YAML by hand if a spot is unsuitable.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from swarm_sim.osm import Airspace  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--world", type=Path, required=True, help="data/worlds/<name>")
ap.add_argument("--clear", type=float, default=45.0, help="min distance to any building, m (pads span ~40 m)")
ap.add_argument("--nofly", type=float, default=100.0, help="min distance to any no-fly zone, m")
ap.add_argument("--pads", nargs=2, type=int, default=[6, 4], metavar=("WEST", "EAST"))
ap.add_argument("--step", type=float, default=10.0, help="grid spacing, m")
ap.add_argument("--edge", type=float, default=100.0,
                help="keep this far inside the extract's edge, m (buildings just outside the box are not in the data)")
ap.add_argument("--min-sep", type=float, default=400.0, help="min distance between the two hubs, m")
ap.add_argument("--write", type=Path, help="write the hubs YAML here")
ap.add_argument("--no-plot", action="store_true")
args = ap.parse_args()

air = Airspace.load(args.world / "airspace.json")
xmin, ymin, xmax, ymax = air.bounds
bld = unary_union([Polygon(b.polygon).buffer(0) for b in air.buildings]) if air.buildings else None
nfz = unary_union([Polygon(n.polygon).buffer(0) for n in air.no_fly]) if air.no_fly else None


def clearance(x: float, y: float):
    p = Point(x, y)
    db = bld.distance(p) if bld is not None else 1e9
    dn = nfz.distance(p) if nfz is not None else 1e9
    return db, dn


cands = []
for x in np.arange(xmin + args.edge, xmax - args.edge + 1e-6, args.step):
    for y in np.arange(ymin + args.edge, ymax - args.edge + 1e-6, args.step):
        db, dn = clearance(float(x), float(y))
        if db >= args.clear and dn >= args.nofly:
            cands.append((float(x), float(y), db))
if not cands:
    sys.exit(f"No open spot has {args.clear:g} m of clearance from buildings and {args.nofly:g} m from no-fly zones. "
             "Try --clear 30 or --nofly 50, or place the hubs by hand.")

width = xmax - xmin
cx = (xmin + xmax) / 2


def pick(side: int):
    """Most open point in the outer third of one side, nudged toward the middle of the north-south range."""
    pool = [c for c in cands if side * (c[0] - cx) > width * 0.18]
    if not pool:
        pool = [c for c in cands if side * (c[0] - cx) > 0]
    if not pool:
        return None
    # score: clearance (capped so a huge field does not dominate) minus a pull toward y = 0 and toward the edge
    def score(c):
        return min(c[2], args.clear * 2.5) - 0.03 * abs(c[1]) - 0.02 * abs(abs(c[0] - cx) - width * 0.35)
    return max(pool, key=score)


w, e = pick(-1), pick(+1)
if w is None or e is None:
    sys.exit("Only one side of the extract has open ground; place the second hub by hand.")
sep = float(np.hypot(w[0] - e[0], w[1] - e[1]))
if sep < args.min_sep:
    print(f"WARNING: the two suggested hubs are only {sep:.0f} m apart (< {args.min_sep:g} m).")

lines = ["hubs:",
         f"  - {{name: west_hub, x: {w[0]:.0f}, y: {w[1]:.0f}, pads: {args.pads[0]}}}   # {w[2]:.0f} m from the nearest building",
         f"  - {{name: east_hub, x: {e[0]:.0f}, y: {e[1]:.0f}, pads: {args.pads[1]}}}   # {e[2]:.0f} m from the nearest building"]
text = "\n".join(lines)
print(f"{len(cands)} open grid points (>= {args.clear:g} m from buildings, >= {args.nofly:g} m from no-fly zones)\n")
print(text)
if args.write:
    header = (f"# Landing hubs for {air.name}, local metres about the extract centre ({air.origin['lat']}, {air.origin['lon']}).\n"
              "# Suggested by scripts/suggest_hubs.py from building and no-fly clearance only: check each spot on the map.\n")
    args.write.write_text(header + text + "\n", encoding="utf-8")
    print(f"\nwrote {args.write}")

if not args.no_plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 6.5))
    for b in air.buildings:
        xs, ys = zip(*b.polygon)
        ax.fill(xs, ys, color="#9aa5b1", lw=0)
    for n in air.no_fly:
        xs, ys = zip(*n.polygon)
        ax.fill(xs, ys, color="#e74c3c", alpha=.35, lw=0)
    for r in air.roads[:2000]:
        pts = r.get("polyline") if isinstance(r, dict) else getattr(r, "polyline", None)
        if pts:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color="#d5dbe1", lw=.5, zorder=0)
    ax.scatter([c[0] for c in cands], [c[1] for c in cands], s=6, color="#2ecc71", alpha=.5, label="open grid points")
    for pt, nm, col in ((w, "west_hub", "#1f77b4"), (e, "east_hub", "#ff7f0e")):
        ax.plot(pt[0], pt[1], "o", ms=11, color=col, mec="k")
        ax.add_patch(plt.Circle((pt[0], pt[1]), args.clear, fill=False, color=col, lw=1.5))
        ax.annotate(f"{nm} ({pt[0]:.0f}, {pt[1]:.0f})", (pt[0], pt[1]), xytext=(8, 8), textcoords="offset points")
    ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax); ax.set_aspect("equal")
    ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)"); ax.legend(loc="lower right")
    ax.set_title(f"{air.name}: suggested hubs (circle = required clearance)")
    out = args.world / "hub_candidates.png"
    fig.savefig(out, dpi=120, bbox_inches="tight")
    print(f"picture: {out}")
