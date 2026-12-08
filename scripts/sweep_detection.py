"""Sweep camera detection range x track-confirmation frames (x recall, x ghost rate) against non-cooperative intruders.

    python scripts/sweep_detection.py --world data/worlds/mini_town [--seeds 1 2 3 4 5 6] [--rate 120] [--resume]

Motivation: docs/decisions.md S54 found that vertical escape widens passes but does not remove them and that the
residual encounters are bounded by detection range and confirmation time. This sweep measures that directly.

All cells run ORCA + descend_inhibit + vertical_escape with the intruder rate held fixed. Two lower/upper bounds
bracket what sensing can do:
  * blind   the camera detects nothing: intruders are never avoided. (Plain `broadcast` sensing is identical,
            because intruders have no Remote ID: it is not an upper bound.)
  * oracle  every intruder within 250 m is detected every frame, 50 ms latency, confirmed on the first detection.
Knobs:
  * range arm   `max_range_m`, the hard detection range (the effective one: the recall table is flat below 16 px,
                see the optics arm), crossed with `confirm_frames`.
  * optics arm  R16, the range at which a target is 16 px wide, set through `hfov_deg`.
  * recall      zero-shot benchmark row vs the "tuned" what-if row from sweep_sensing.py.
  * ghost rate  `false_positives_per_frame`: what a short confirmation window costs.

Seeds are paired across cells: the same seed gives the same missions and intruders, so cell differences are
paired differences. Writes docs/results/detection_sweep.md, docs/figures/detection_sweep.png and
docs/results/detection_sweep.json (raw per-seed records). --resume reuses finished runs found in --out.
"""
import argparse
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

TUNED_RECALL = [0.5, 0.7, 0.8, 0.85, 0.9]          # same what-if as scripts/sweep_sensing.py
BASE = {"r16": 34.0, "confirm": 2, "recall": "zeroshot", "fp": 0.0, "mr": 250.0}      # the existing `vision` cell

ap = argparse.ArgumentParser()
ap.add_argument("--world", type=Path, required=True)
ap.add_argument("--config", type=Path, default=ROOT / "configs/tier_a.yaml")
ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6])
ap.add_argument("--rate", type=float, default=120.0, help="intruders per hour")
ap.add_argument("--ranges", type=float, nargs="*", default=[8, 16, 34, 75, 160], help="optics arm: R16, metres")
ap.add_argument("--max-ranges", type=float, nargs="*", default=[],
                help="range arm: extra hard detection ranges in metres (250 = the baseline, always included). Empty by default: "
                     "the oracle cell shows no headroom, see docs/decisions.md S55")
ap.add_argument("--confirms", type=int, nargs="+", default=[1, 2, 3, 5])
ap.add_argument("--fp-rates", type=float, nargs="*", default=[0.01, 0.05], help="ghosts per camera frame")
ap.add_argument("--fp-range", type=float, default=75.0, help="R16 for the ghost-rate arm")
ap.add_argument("--workers", type=int, default=os.cpu_count() or 2)
ap.add_argument("--out", type=Path, default=ROOT / "runs_detection")
ap.add_argument("--md", type=Path, default=ROOT / "docs/results/detection_sweep.md")
ap.add_argument("--fig", type=Path, default=ROOT / "docs/figures/detection_sweep.png")
ap.add_argument("--json", type=Path, default=ROOT / "docs/results/detection_sweep.json",
                help="raw per-seed records")
ap.add_argument("--resume", action="store_true", help="reuse finished cells already in --out")
args = ap.parse_args()


def hfov_for(r16: float, size_m: float = 0.45, ref_px: int = 640) -> float:
    f_px = r16 * 16.0 / size_m
    return math.degrees(2 * math.atan((ref_px / 2.0) / f_px))


def cell_id(c) -> str:
    if c["sense"] != "vision":
        return c["sense"]
    mr = "" if c.get("mr", 250.0) == 250.0 else f"_M{c['mr']:g}"
    return f"R{c['r16']:g}_C{c['confirm']}_{c['recall']}_fp{c['fp']:g}{mr}"


# ---------------------------------------------------------------- the design
design = [{"sense": "blind", **BASE}, {"sense": "oracle", **BASE}]
for m in sorted({*args.max_ranges, 250.0}):                 # range arm: the effective detection range
    for k in args.confirms:
        design.append({"sense": "vision", "r16": 34.0, "confirm": k, "recall": "zeroshot", "fp": 0.0, "mr": m})
for r in args.ranges:                                       # optics arm: apparent-size scale, zero-shot recall
    for k in args.confirms:
        design.append({"sense": "vision", "r16": r, "confirm": k, "recall": "zeroshot", "fp": 0.0, "mr": 250.0})
for r in args.ranges:                                       # does better recall change the picture?
    design.append({"sense": "vision", "r16": r, "confirm": 2, "recall": "tuned", "fp": 0.0, "mr": 250.0})
for fp in args.fp_rates:                                    # what a short confirmation window costs
    for k in args.confirms:
        design.append({"sense": "vision", "r16": args.fp_range, "confirm": k, "recall": "zeroshot", "fp": fp,
                       "mr": 250.0})
seen, cells_def = set(), []
for c in design:
    if cell_id(c) not in seen:
        seen.add(cell_id(c))
        cells_def.append(c)

base_cfg = yaml.safe_load(args.config.read_text())
jobs = []
for c in cells_def:
    cfg = json.loads(json.dumps(base_cfg))
    cfg["demand_per_hour"]["intruder"] = args.rate
    cfg["orca"] = (cfg.get("orca") or {}) | {"descend_inhibit": True, "vertical_escape": True}
    if c["sense"] == "blind":                    # camera on, detects nothing: no avoidance of intruders at all
        cfg["sensing"] = {"recall": [0.0] * 5}
    elif c["sense"] == "oracle":                 # sees every intruder within 250 m, every frame, confirms at once
        cfg["sensing"] = {"recall": [1.0] * 5, "latency_ms": [50.0] * 4, "confirm_frames": 1}
    elif c["sense"] == "vision":
        s = {"hfov_deg": round(hfov_for(c["r16"]), 3), "confirm_frames": c["confirm"],
             "false_positives_per_frame": c["fp"], "max_range_m": c["mr"]}
        if c["recall"] == "tuned":
            s["recall"] = TUNED_RECALL
        cfg["sensing"] = s
    else:
        cfg["sensing"] = None
    cfg_path = args.out / "_cfg" / f"{cell_id(c)}.yaml"
    cfg_path.parent.mkdir(parents=True, exist_ok=True)
    cfg_path.write_text(yaml.safe_dump(cfg))
    for seed in args.seeds:
        jobs.append({**c, "id": cell_id(c), "seed": seed, "cfg": cfg_path})


def run_job(j):
    out_dir = args.out / j["id"] / f"s{j['seed']}"
    done = list(out_dir.glob("*/metrics.json")) if args.resume else []
    if not done:
        cmd = [sys.executable, str(ROOT / "scripts/run_tier_a.py"), "--world", str(args.world),
               "--config", str(j["cfg"]), "--policy", "orca", "--seed", str(j["seed"]), "--out", str(out_dir)]
        if j["sense"] != "broadcast":
            cmd += ["--sensing", "vision"]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            return j | {"error": proc.stderr[-800:]}
        done = list(out_dir.glob("*/metrics.json"))
    run_dir = done[0].parent
    met = json.loads(done[0].read_text())
    events = json.loads((run_dir / "events.json").read_text())
    missions = json.loads((run_dir / "missions.json").read_text())
    coop = {m["id"]: m["cooperative"] for m in missions}
    los = events["los"]
    ci = [e for e in los if e.get("intruder") and (coop[e["a"]] or coop[e["b"]]) and not e["terminal"]]
    info = met["params"]["policy_info"]
    stats, sstats = info["stats"], info.get("sensor", {}).get("stats", {})
    nc = sstats.get("confirm_ranges_nc_m", [])
    n_intr = sum(1 for m in missions if m["kind"] == "intruder")
    fh = met["flight_hours"]
    return j | {
        "flight_hours": fh, "n_intruders": n_intr,
        "ci_events": len(ci), "ci_per_fh": len(ci) / fh if fh else None,
        "ci_min_dist_m": min(e["min_dist_m"] for e in ci) if ci else None,
        "conformance": met["conformance"]["rate"], "delay_median_s": met["delay_s_vs_plan"]["median"],
        "escapes": stats["escapes"], "escape_blocked": stats["escape_blocked"],
        "descent_inhibited": stats["descent_inhibited"],
        "confirm_nc_n": len(nc), "confirm_nc_median_m": float(np.median(nc)) if nc else None,
        "confirm_nc_p10_m": float(np.percentile(nc, 10)) if nc else None,
        "ghost_confirmations": sstats.get("false_positives"), "frames": sstats.get("frames"),
    }


print(f"{len(cells_def)} cells x {len(args.seeds)} seeds = {len(jobs)} runs on {args.workers} workers", flush=True)
records = []
with ThreadPoolExecutor(max_workers=args.workers) as pool:
    for k, r in enumerate(pool.map(run_job, jobs), 1):
        records.append(r)
        if k % 10 == 0 or k == len(jobs):
            print(f"  {k}/{len(jobs)}", flush=True)
errors = [r for r in records if "error" in r]
if errors:
    for r in errors[:5]:
        print(f"FAILED {r['id']} s{r['seed']}:\n{r['error']}", file=sys.stderr)
    sys.exit(1)
args.json.parent.mkdir(parents=True, exist_ok=True)
args.json.write_text(json.dumps([{k: (str(v) if isinstance(v, Path) else v) for k, v in r.items()}
                                                 for r in records], indent=1))

# ---------------------------------------------------------------- aggregation
from scipy import stats as st  # noqa: E402


def cell_recs(cid):
    return sorted((r for r in records if r["id"] == cid), key=lambda r: r["seed"])


def vals(cid, key):
    return np.array([r[key] for r in cell_recs(cid) if r.get(key) is not None], float)


def ms(cid, key, nd=2):
    v = vals(cid, key)
    return "-" if not len(v) else f"{v.mean():.{nd}f} ± {v.std(ddof=1) if len(v) > 1 else 0.0:.{nd}f}"


def paired(cid, ref, key="ci_events"):
    """Mean paired difference (cell - ref) over seeds with a 95 % t interval."""
    a, b = vals(cid, key), vals(ref, key)
    n = min(len(a), len(b))
    if n < 2:
        return "-"
    d = a[:n] - b[:n]
    half = st.t.ppf(0.975, n - 1) * d.std(ddof=1) / math.sqrt(n)
    return f"{d.mean():+.2f} [{d.mean() - half:+.2f}, {d.mean() + half:+.2f}]"


ref = cell_id({"sense": "vision", **BASE})
blind = cell_id({"sense": "blind", **BASE})
oracle = cell_id({"sense": "oracle", **BASE})
n_seeds = len(args.seeds)
L = ["# Detection sweep: detection range x confirmation frames", "",
     f"World `{args.world.name}`, {args.rate:g} intruders/h, ORCA + descend_inhibit + vertical_escape, "
     f"seeds {args.seeds} (paired across cells), generated by `scripts/sweep_detection.py`. "
     "`R16` is the range at which a target is 16 px wide (set through `hfov_deg`); the baseline is the zero-shot "
     "benchmark row at R16 = 34 m (hfov 30). `ci events` = en-route loss-of-separation events between the fleet "
     "and non-cooperative intruders, per run; `warn` = median range at which an intruder's track confirms. "
     "Cells show mean ± std over seeds; `Δ vs baseline` is the paired mean difference with a 95 % t interval "
     f"(n = {n_seeds}, so intervals are wide: an interval that spans 0 is not an effect).", ""]
L += ["Reference cells (events per run, mean ± std): "
      f"**blind** (nothing detected: intruders are never avoided) {ms(blind, 'ci_events')}, "
      f"min dist {ms(blind, 'ci_min_dist_m', 1)} m; "
      f"**baseline vision** (zero-shot, 250 m, confirm 2) {ms(ref, 'ci_events')}; "
      f"**oracle** (every intruder within 250 m detected every frame, confirmed at once) "
      f"{ms(oracle, 'ci_events')}, min dist {ms(oracle, 'ci_min_dist_m', 1)} m. Paired Δ oracle vs blind "
      f"(the most that detection can buy): {paired(oracle, blind)}; oracle vs baseline: {paired(oracle, ref)}.", ""]


def table(title, rows, extra_cols=()):
    out = [f"## {title}", "",
           "| max range m | R16 m | confirm | recall | ghosts/frame | ci events | Δ vs baseline | min dist m | warn m (median) | "
           "warn m (p10) | conformance | escapes | blocked |" + "".join(f" {c[0]} |" for c in extra_cols),
           "|---|---|---|---|---|---|---|---|---|---|---|---|---|" + "---|" * len(extra_cols)]
    for c in rows:
        cid = cell_id(c)
        out.append(f"| {c.get('mr', 250.0):g} | {c['r16']:g} | {c['confirm']} | {c['recall']} | {c['fp']:g} | {ms(cid, 'ci_events')} | "
                   f"{paired(cid, ref)} | {ms(cid, 'ci_min_dist_m', 1)} | {ms(cid, 'confirm_nc_median_m', 1)} | "
                   f"{ms(cid, 'confirm_nc_p10_m', 1)} | {ms(cid, 'conformance')} | {ms(cid, 'escapes', 1)} | "
                   f"{ms(cid, 'escape_blocked', 1)} |" + "".join(f" {ms(cid, c[1], 1)} |" for c in extra_cols))
    return out + [""]


rng_arm = [c for c in cells_def if c["sense"] == "vision" and c["recall"] == "zeroshot" and c["fp"] == 0.0
           and c["r16"] == 34.0]
optics = [c for c in cells_def if c["sense"] == "vision" and c["recall"] == "zeroshot" and c["fp"] == 0.0
          and c["mr"] == 250.0]
tuned = [c for c in cells_def if c["recall"] == "tuned"]
ghost = [c for c in cells_def if c["fp"] > 0]
L += table("Range arm: hard detection range x confirmation frames (zero-shot recall, no ghosts, R16 = 34 m)"
           if args.max_ranges else "Baseline optics (R16 = 34 m, 250 m cap): confirmation frames", rng_arm)
L += table("Optics arm: R16 (apparent size) x confirmation frames (zero-shot recall, 250 m cap). Flat by "
           "construction of the recall table: below 16 px the per-frame recall is one constant (8 %), so "
           "R16 only moves where the larger-size bins begin, not how far a target can be detected", optics)
L += table("Tuned recall (confirm = 2): does better recall change the picture?", tuned)
if ghost:
    L += table(f"Ghost-rate arm (R16 = {args.fp_range:g} m, zero-shot recall): what a short confirmation window costs",
               [{"sense": "vision", "r16": args.fp_range, "confirm": k, "recall": "zeroshot", "fp": 0.0, "mr": 250.0}
                for k in args.confirms] + ghost,
               extra_cols=[("ghost frames", "ghost_confirmations")])
args.md.parent.mkdir(parents=True, exist_ok=True)
args.md.write_text("\n".join(L) + "\n", encoding="utf-8")

# ---------------------------------------------------------------- figure
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

def oc(r, k, fp=0.0):
    return cell_id({"sense": "vision", "r16": r, "confirm": k, "recall": "zeroshot", "fp": fp, "mr": 250.0})


fig, axs = plt.subplots(1, 3, figsize=(15, 4.4))
for k in args.confirms:                                    # 1: events vs optics, bracketed by blind / oracle
    m = [vals(oc(r, k), "ci_events") for r in args.ranges]
    axs[0].errorbar(args.ranges, [v.mean() for v in m], yerr=[st.sem(v) if len(v) > 1 else 0 for v in m],
                    marker="o", capsize=3, label=f"confirm {k}", alpha=0.85)
for cid, col, lab in ((blind, "r", "blind (no avoidance)"), (oracle, "g", "oracle (perfect detection)")):
    v = vals(cid, "ci_events")
    axs[0].axhline(v.mean(), color=col, ls="--", lw=1.2, label=lab)
    axs[0].axhspan(v.mean() - st.sem(v), v.mean() + st.sem(v), color=col, alpha=0.08)
axs[0].set_xscale("log"); axs[0].set_xticks(args.ranges, [f"{r:g}" for r in args.ranges])       # noqa: E702
axs[0].set_xlabel("R16: range at which a target is 16 px wide (m)")
axs[0].set_ylabel("coop-intruder LoS events / run (mean ± s.e.m.)")
axs[0].set_title("events: every cell is within noise of blind and oracle"); axs[0].legend(fontsize=7.5)    # noqa: E702
for k in args.confirms:                                    # 2: how far out an intruder's track confirms
    m = [vals(oc(r, k), "confirm_nc_median_m") for r in args.ranges]
    axs[1].plot(args.ranges, [v.mean() if len(v) else np.nan for v in m], marker="o", label=f"confirm {k}")
axs[1].set_xscale("log"); axs[1].set_xticks(args.ranges, [f"{r:g}" for r in args.ranges])       # noqa: E702
axs[1].set_xlabel("R16 (m)"); axs[1].set_ylabel("median range at intruder track confirmation (m)")   # noqa: E702
axs[1].set_title("warning distance"); axs[1].legend(fontsize=8)                                 # noqa: E702
if ghost:                                                  # 3: what a short confirmation window costs
    for fp in [0.0, *args.fp_rates]:
        e = [vals(oc(args.fp_range, k, fp), "escapes") for k in args.confirms]
        axs[2].errorbar(args.confirms, [v.mean() for v in e], yerr=[st.sem(v) if len(v) > 1 else 0 for v in e],
                        marker="o", capsize=3, label=f"{fp:g} ghosts / frame")
    axs[2].set_yscale("log"); axs[2].set_xticks(args.confirms)                                  # noqa: E702
    axs[2].set_xlabel("confirm frames"); axs[2].set_ylabel("vertical escapes / run (mean ± s.e.m.)")   # noqa: E702
    axs[2].set_title(f"nuisance cost of a short window (R16 = {args.fp_range:g} m)"); axs[2].legend(fontsize=8)   # noqa: E702
fig.tight_layout()
args.fig.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(args.fig, dpi=130)
print("\n".join(L))
print(f"-> {args.md}, {args.fig}, {args.json}")
