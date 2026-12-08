"""Sweep intruder rate x sensing variant x seeds and aggregate the DAA metrics.

    python scripts/sweep_sensing.py --world data/worlds/mini_town [--seeds 1..5] [--rates 0 60 120]

Runs scripts/run_tier_a.py per cell (parallel) into --out, then aggregates per cell over seeds:
en-route coop-intruder LoS per flight hour (the headline; coop-intruder and intruder-intruder
events are split via the missions' cooperative flag), min coop-intruder distance, conformance
rate, delay vs plan, and the policy's descent-inhibit / vertical-escape counters. All cells run ORCA
with descend_inhibit + vertical_escape (the DAA stack): the question here is sensing quality, not
the avoidance rules. Writes a markdown table to --md and the raw per-seed records to --json.
"""
import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

SENSES = {
    "broadcast": {},                                        # Remote ID only; camera off
    "vision": {"cli": ["--sensing", "vision"]},             # zero-shot bench row (yolo26n int8)
    "tuned": {"cli": ["--sensing", "vision"],               # what-if: fine-tuned recall, same latency
              "sensing": {"recall": [0.5, 0.7, 0.8, 0.85, 0.9]}},
}

ap = argparse.ArgumentParser()
ap.add_argument("--world", type=Path, required=True, help="data/worlds/<name> (from osm_to_world.py)")
ap.add_argument("--config", type=Path, default=ROOT / "configs/tier_a.yaml")
ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
ap.add_argument("--rates", type=float, nargs="+", default=[0, 60, 120], help="intruders per hour")
ap.add_argument("--workers", type=int, default=8)
ap.add_argument("--out", type=Path, default=ROOT / "runs_sweep")
ap.add_argument("--md", type=Path, default=ROOT / "docs/results_sensing_sweep.md")
ap.add_argument("--json", type=Path, default=None, help="raw per-seed records (default: <out>/sweep.json)")
args = ap.parse_args()

base = yaml.safe_load(args.config.read_text())
cells = []
for rate in args.rates:
    for sense, spec in SENSES.items():
        cfg = json.loads(json.dumps(base))                              # deep copy
        cfg["demand_per_hour"]["intruder"] = rate
        cfg["orca"] = (cfg.get("orca") or {}) | {"descend_inhibit": True, "vertical_escape": True}
        cfg["sensing"] = spec.get("sensing")                            # null: CLI flag decides
        cfg_path = args.out / "_cfg" / f"r{rate:g}_{sense}.yaml"
        cfg_path.parent.mkdir(parents=True, exist_ok=True)
        cfg_path.write_text(yaml.safe_dump(cfg))
        for seed in args.seeds:
            cells.append({"rate": rate, "sense": sense, "seed": seed, "cfg": cfg_path,
                          "cli": spec.get("cli", [])})


def run_cell(cell):
    out_dir = args.out / f"r{cell['rate']:g}"          # the run tag has no rate: keep cells apart
    cmd = [sys.executable, str(ROOT / "scripts/run_tier_a.py"), "--world", str(args.world),
           "--config", str(cell["cfg"]), "--policy", "orca", "--seed", str(cell["seed"]),
           "--out", str(out_dir)] + cell["cli"]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        return cell | {"error": proc.stderr[-800:]}
    run_dir = out_dir / cell["run"]
    met = json.loads(run_dir.joinpath("metrics.json").read_text())
    events = json.loads(run_dir.joinpath("events.json").read_text())
    missions = json.loads(run_dir.joinpath("missions.json").read_text())
    coop = {m["id"]: m["cooperative"] for m in missions}
    los = events["los"]
    ci = [e for e in los if e.get("intruder") and (coop[e["a"]] or coop[e["b"]]) and not e["terminal"]]
    ii = [e for e in los if e.get("intruder") and not (coop[e["a"]] or coop[e["b"]]) and not e["terminal"]]
    cc = [e for e in los if not e.get("intruder") and not e["terminal"]]
    stats = met["params"]["policy_info"]["stats"]
    sensor = met["params"]["policy_info"].get("sensor", {}).get("stats", {})
    fh = met["flight_hours"]
    return cell | {
        "run": cell["run"], "flight_hours": fh,
        "coop_intr_los": len(ci), "intr_intr_los": len(ii), "coop_coop_los": len(cc),
        "ci_per_fh": len(ci) / fh if fh else None,
        "ci_min_dist_m": round(min(e["min_dist_m"] for e in ci), 2) if ci else None,
        "conformance": met["conformance"]["rate"],
        "delay_median_s": met["delay_s_vs_plan"]["median"],
        "descent_inhibited": stats["descent_inhibited"], "descent_transit": stats["descent_transit"],
        "descent_forced": stats["descent_forced"],
        "escapes": stats["escapes"], "escape_steps": stats["escape_steps"],
        "escape_blocked": stats["escape_blocked"],
        "confirmations": sensor.get("confirmations"),
    }


# run_tier_a prints the output dir as its last line; resolve it deterministically instead
for cell in cells:
    stag = ""
    if cell["sense"] != "broadcast":
        stag = "-vis-yolo26n-int8" + ("-cust" if "sensing" in SENSES[cell["sense"]] else "")
    cell["run"] = f"{args.world.name}_orca{stag}_s{cell['seed']}_x1"

with ThreadPoolExecutor(max_workers=args.workers) as pool:
    records = list(pool.map(run_cell, cells))

errors = [r for r in records if "error" in r]
if errors:
    for r in errors:
        print(f"FAILED r{r['rate']:g} {r['sense']} s{r['seed']}:\n{r['error']}", file=sys.stderr)
    sys.exit(1)


def agg(rs, key):
    vals = [r[key] for r in rs if r.get(key) is not None]
    if not vals:
        return "-"
    m, s = float(np.mean(vals)), float(np.std(vals))
    return f"{m:.2f} ± {s:.2f}"


lines = ["# Sensing sweep: intruder rate x sensing variant x seeds", "",
         f"World `{args.world.name}`, ORCA + descend_inhibit + vertical_escape, seeds {args.seeds}, "
         f"generated by `scripts/sweep_sensing.py`. Coop-intruder = LoS events between the fleet and "
         f"non-cooperative intruders (en-route); intruder-intruder pairs are unreachable and listed "
         f"for context. ci/fh is per flight hour; mean ± std over seeds.", "",
         "| intruders/h | sensing | coop-intr LoS/fh | coop-intr events | min dist m | conformance | "
         "delay median s | inhibited | transit | escapes | esc-steps | esc-blocked | confirmations | "
         "intr-intr events |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
for rate in args.rates:
    for sense in SENSES:
        rs = [r for r in records if r["rate"] == rate and r["sense"] == sense]
        lines.append(f"| {rate:g} | {sense} | {agg(rs, 'ci_per_fh')} | {agg(rs, 'coop_intr_los')} | "
                     f"{agg(rs, 'ci_min_dist_m')} | {agg(rs, 'conformance')} | "
                     f"{agg(rs, 'delay_median_s')} | {agg(rs, 'descent_inhibited')} | "
                     f"{agg(rs, 'descent_transit')} | {agg(rs, 'escapes')} | "
                     f"{agg(rs, 'escape_steps')} | {agg(rs, 'escape_blocked')} | "
                     f"{agg(rs, 'confirmations')} | {agg(rs, 'intr_intr_los')} |")
args.md.parent.mkdir(parents=True, exist_ok=True)
args.md.write_text("\n".join(lines) + "\n", encoding="utf-8")
json_path = args.json or args.out / "sweep.json"
json_path.write_text(json.dumps([{k: (str(v) if isinstance(v, Path) else v)
                                  for k, v in r.items() if k != "error"} for r in records], indent=1),
                     encoding="utf-8")
print("\n".join(lines))
print(f"-> {args.md} and {json_path}")
