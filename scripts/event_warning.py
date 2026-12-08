"""How much warning did a vehicle have before each en-route loss of separation with an intruder?

    python scripts/event_warning.py runs_detection/oracle            # a directory of run directories (any depth)

For every en-route LoS event between a cooperative vehicle and a non-cooperative intruder in the runs found under
the given directories, prints the warning time (seconds from the intruder first being within --range metres
horizontally until the event starts, looking back at most --window s), the vertical gap at the event, the
cooperative vehicle's mean horizontal speed over the look-back window and the intruder's. Run it on an oracle
sensing cell: if warning is long there, the encounter was not detection-limited (docs/decisions.md S55).
"""
import argparse
import json
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("dirs", type=Path, nargs="+")
ap.add_argument("--range", type=float, default=250.0, help="horizontal range counted as 'in view', metres")
ap.add_argument("--window", type=float, default=30.0, help="look-back limit, seconds")
args = ap.parse_args()

rows = []
for root in args.dirs:
    for ev_path in sorted(root.rglob("events.json")):
        d = ev_path.parent
        missions = json.loads((d / "missions.json").read_text())
        coop = {m["id"]: m["cooperative"] for m in missions}
        z = np.load(d / "tracks.npz")
        T, P = z["times"], z["tracks"]
        dt = float(np.median(np.diff(T)))
        for e in json.loads(ev_path.read_text())["los"]:
            if not (e.get("intruder") and (coop[e["a"]] or coop[e["b"]]) and not e["terminal"]):
                continue
            a, b = (e["a"], e["b"]) if coop[e["a"]] else (e["b"], e["a"])
            i0 = int(np.searchsorted(T, e["t_start"]))
            w = slice(max(0, i0 - int(args.window / dt)), i0 + 1)
            pa, pb = P[w, a], P[w, b]
            ok = ~np.isnan(pa[:, 0]) & ~np.isnan(pb[:, 0])
            h = np.hypot(*(pa[:, :2] - pb[:, :2]).T)
            near = np.flatnonzero(ok & (h < args.range))
            warn = float(T[i0] - T[w][near[0]]) if len(near) else float("nan")
            speed = lambda p: float(np.linalg.norm(np.diff(p[ok][:, :2], axis=0), axis=1).mean() / dt) if ok.sum() > 2 else float("nan")  # noqa: E731
            rows.append((d.parent.name + "/" + d.name[-12:], e["t_start"], e["min_dist_m"], warn,
                         float(abs(pa[-1, 2] - pb[-1, 2])), speed(pa), speed(pb)))

print(f"{'run':28} {'t_start':>8} {'min_dist':>8} {'warn_s':>7} {'dz_m':>6} {'v_coop':>7} {'v_intr':>7}")
for r in rows:
    print(f"{r[0]:28} {r[1]:8.1f} {r[2]:8.1f} {r[3]:7.1f} {r[4]:6.1f} {r[5]:7.1f} {r[6]:7.1f}")
if rows:
    w = np.array([r[3] for r in rows])
    slow = sum(r[5] < 5.0 for r in rows)
    print(f"\n{len(rows)} events; warning s: min {np.nanmin(w):.1f}, median {np.nanmedian(w):.1f}, "
          f"max {np.nanmax(w):.1f}; cooperative vehicle slower than 5 m/s horizontally in {slow}")
