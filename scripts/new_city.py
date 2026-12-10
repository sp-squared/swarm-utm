"""Build and study a new city in one go: OSM extract -> world -> hubs -> Tier A runs -> GIS outputs -> imagery.

    python scripts/new_city.py --name riverside_downtown --bbox 33.9776 -117.3805 33.9836 -117.3677
    python scripts/new_city.py --name riverside_downtown --from world          # after checking / editing the hubs
    python scripts/new_city.py --name my_city --osm my_city.osm --hubs-file my_hubs.yaml

Steps, in order: fetch  (download or copy the OSM extract and build a first world)
                 hubs   (suggest two hubs with scripts/suggest_hubs.py, then STOP so you can look at the picture)
                 world  (rebuild the world with the hubs; fails if a pad is too close to a building or a no-fly zone)
                 tier-a (baseline and ORCA + FCFS runs for each seed)
                 gis    (scripts/gis_workflow.py on each pair of runs)
                 imagery(USGS photo for the Gazebo ground; a failure here is only a warning)
It stops at the first failing step and says how to carry on (--from STEP). The PX4 flight (Docker) and the Cesium
viewer are not run; the commands for them are printed at the end.
"""
import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STEPS = ["fetch", "hubs", "world", "tier-a", "gis", "imagery"]

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--name", required=True, help="world name: data/worlds/<name>")
src = ap.add_mutually_exclusive_group()
src.add_argument("--bbox", nargs=4, type=float, metavar=("S", "W", "N", "E"), help="download this box from OpenStreetMap")
src.add_argument("--osm", type=Path, help="use this OSM XML file instead of downloading")
ap.add_argument("--hubs-file", type=Path, help="hubs YAML (default configs/hubs_<name>.yaml; created by the hubs step)")
ap.add_argument("--accept-hubs", action="store_true", help="do not stop after suggesting hubs (you have not looked at them)")
ap.add_argument("--seeds", nargs="+", type=int, default=[1])
ap.add_argument("--rate-scale", type=float, default=5.0, help="demand multiplier for the Tier A runs")
ap.add_argument("--config", type=Path, help="Tier A config for the runs (default configs/tier_a.yaml)")
ap.add_argument("--from", dest="start", choices=STEPS, default="fetch", help="first step to run")
ap.add_argument("--to", dest="stop", choices=STEPS, default="imagery", help="last step to run")
ap.add_argument("--refetch", action="store_true", help="download the extract again even if it is already there")
ap.add_argument("--no-basemap", action="store_true", help="GIS web map without the OpenStreetMap tile layer")
ap.add_argument("--require-imagery", action="store_true", help="fail (not warn) if the imagery download fails")
args = ap.parse_args()

name = args.name
world = ROOT / "data/worlds" / name
osm = world / f"{name}.osm"
hubs = args.hubs_file or ROOT / "configs" / f"hubs_{name}.yaml"
py = sys.executable
t_all = time.monotonic()


def step_range():
    i, j = STEPS.index(args.start), STEPS.index(args.stop)
    return STEPS[i:j + 1]


def say(msg=""):
    print(msg, flush=True)


def fail(step: str, why: str, hint: str = ""):
    say(f"\nFAILED at step '{step}': {why}")
    if hint:
        say(hint)
    say(f"Carry on from there with:  python scripts/new_city.py --name {name} --from {step}"
        + (" ... (same other options)" if step != "fetch" else ""))
    sys.exit(1)


def run(step: str, cmd: list, hint: str = "", ok_fail: bool = False):
    """Run a script from the repo root, showing its output. Returns (returncode, lines)."""
    say(f"\n$ {' '.join(str(c) for c in cmd)}")
    p = subprocess.Popen([py, "-u", *map(str, cmd)], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, encoding="utf-8", errors="replace")
    lines = []
    for line in p.stdout:                               # type: ignore[union-attr]
        print(line, end="", flush=True)
        lines.append(line.rstrip("\n"))
    p.wait()
    if p.returncode != 0 and not ok_fail:
        fail(step, f"exit code {p.returncode}", hint)
    return p.returncode, lines


def summary_json() -> dict:
    return json.loads((world / "summary.json").read_text(encoding="utf-8"))


def header(step: str):
    say(f"\n=== {step} " + "=" * (60 - len(step)))


def last_arrow(lines: list) -> Path:
    for ln in reversed(lines):
        if ln.startswith("->"):
            return Path(ln[2:].strip())
    raise RuntimeError("the run did not print its output folder")


steps = step_range()
say(f"New city '{name}': steps {', '.join(steps)}")

# ------------------------------------------------------------------ fetch
if "fetch" in steps:
    header("fetch")
    if args.osm:
        if not args.osm.exists():
            fail("fetch", f"{args.osm} not found")
        world.mkdir(parents=True, exist_ok=True)
        import xml.etree.ElementTree as ET
        try:
            ET.parse(args.osm)
        except ET.ParseError as e:
            fail("fetch", f"{args.osm} is not valid XML ({e})", "If it was saved on Windows with accents, re-save it as UTF-8.")
        if args.osm.resolve() != osm.resolve():
            shutil.copy(args.osm, osm)
        run("fetch", ["scripts/osm_to_world.py", "--osm", osm, "--name", name])
    elif osm.exists() and not args.refetch:
        say(f"extract already there: {osm} (use --refetch to download again)")
        run("fetch", ["scripts/osm_to_world.py", "--osm", osm, "--name", name])
    elif args.bbox:
        run("fetch", ["scripts/osm_to_world.py", "--fetch", *map(str, args.bbox), "--name", name],
            "The Overpass servers are often busy: just run the same command again in a few minutes, or download the "
            "area from openstreetmap.org (Export) and pass it with --osm FILE.")
    else:
        fail("fetch", "no extract yet: give --bbox S W N E or --osm FILE")
    s = summary_json()
    if s["buildings"] < 1:
        fail("fetch", "the extract has no buildings", "Check the box: S W N E in degrees, south < north, west < east.")
    hs = s["building_height_sources"]
    say(f"-> {s['buildings']} buildings ({hs}), tallest {s['max_building_m']} m, {s['no_fly_zones']} no-fly zones, "
        f"{s['roads']} roads")

# ------------------------------------------------------------------ hubs
if "hubs" in steps:
    header("hubs")
    if hubs.exists():
        say(f"using the hubs already in {hubs}:\n" + hubs.read_text(encoding="utf-8"))
    else:
        run("hubs", ["scripts/suggest_hubs.py", "--world", world, "--write", hubs],
            "Try --clear 30 --nofly 50 with scripts/suggest_hubs.py, or write the hubs YAML by hand.")
        if not args.accept_hubs:
            say(f"\nSTOP: look at the picture before going on:  {world / 'hub_candidates.png'}")
            say("Check both hubs sit on open ground (a parking lot, a park), not inside a block or a private yard. "
                f"Edit {hubs} if not.")
            say(f"Then:  python scripts/new_city.py --name {name} --from world" + "  (add your other options)")
            sys.exit(3)

# ------------------------------------------------------------------ world
if "world" in steps:
    header("world")
    if not hubs.exists():
        fail("hubs", f"{hubs} does not exist")
    run("world", ["scripts/osm_to_world.py", "--osm", osm, "--name", name, "--hubs", hubs])
    s = summary_json()
    if not s["hubs"]:
        fail("world", "the world has no hubs", f"Check {hubs} starts with 'hubs:' and lists at least one hub.")
    if s["hub_problems"]:
        fail("hubs", "pads too close to buildings or no-fly zones:\n  " + "\n  ".join(s["hub_problems"]),
             f"Move those hubs in {hubs} (or fewer pads), then rerun.")
    say(f"-> hubs {s['hubs']}, no clearance problems")

# ------------------------------------------------------------------ tier-a
pairs: dict[int, tuple[Path, Path]] = {}
cfg = ["--config", args.config] if args.config else []
if "tier-a" in steps:
    header("tier-a")
    for seed in args.seeds:
        base = ["scripts/run_tier_a.py", "--world", world, "--seed", seed, "--rate-scale", args.rate_scale, *cfg]
        _, l1 = run("tier-a", [*base, "--policy", "none"])
        _, l2 = run("tier-a", [*base, "--policy", "orca", "--scheduler", "fcfs"])
        pairs[seed] = (last_arrow(l1), last_arrow(l2))
else:                                                    # resume: the run folders have predictable names
    for seed in args.seeds:
        sc = f"x{args.rate_scale:g}"
        a, b = (ROOT / "runs" / f"{name}_none_s{seed}_{sc}", ROOT / "runs" / f"{name}_orca-fcfs_s{seed}_{sc}")
        if a.exists() and b.exists():
            pairs[seed] = (a, b)

# ------------------------------------------------------------------ gis
gpkgs: list[Path] = []
if "gis" in steps:
    header("gis")
    for seed in args.seeds:
        if seed not in pairs:
            fail("tier-a", f"no run folders for seed {seed}")
        cmd = ["scripts/gis_workflow.py", *pairs[seed]]
        if not args.no_basemap:
            rc, _ = run("gis", [*cmd, "--basemap"], ok_fail=True)
            if rc != 0:
                say("WARNING: the web map with the OpenStreetMap tile layer failed (no network?); trying without it")
                run("gis", cmd)
        else:
            run("gis", cmd)
for seed in args.seeds:
    for r in pairs.get(seed, ()):
        g = ROOT / "gis" / r.name / f"{r.name}.gpkg"
        if g.exists():
            gpkgs.append(g)

# ------------------------------------------------------------------ imagery
if "imagery" in steps:
    header("imagery")
    rc, _ = run("imagery", ["scripts/fetch_imagery.py", "--world", world], ok_fail=not args.require_imagery)
    if rc != 0:
        say("WARNING: no ground imagery (the USGS service was busy or unreachable). Everything else is fine: Gazebo "
            f"uses the plain green ground.\nTry again later:  python scripts/fetch_imagery.py --world {world}")

# ------------------------------------------------------------------ summary
header("summary")
for seed, (a, b) in pairs.items():
    try:
        ma = json.loads((a / "metrics.json").read_text(encoding="utf-8"))
        mb = json.loads((b / "metrics.json").read_text(encoding="utf-8"))
    except OSError:
        continue
    sch = mb.get("schedule", {})
    say(f"seed {seed}:  {ma['missions']} missions")
    say(f"  {'':34}{'baseline':>12}{'ORCA+FCFS':>12}")
    rows = [("en-route loss of separation", ma["los_events"]["en_route"], mb["los_events"]["en_route"]),
            ("terminal loss of separation", ma["los_events"]["terminal"], mb["los_events"]["terminal"]),
            ("building / no-fly intrusions", ma["intrusions"]["building"] + ma["intrusions"]["no_fly"],
             mb["intrusions"]["building"] + mb["intrusions"]["no_fly"]),
            ("flights delayed on the ground", ma["ground_delay_s"].get("delayed", 0), mb["ground_delay_s"].get("delayed", 0)),
            ("median ground delay (s)", ma["ground_delay_s"]["median"], mb["ground_delay_s"]["median"]),
            ("flight hours", ma["flight_hours"], mb["flight_hours"]),
            ("conformance", round(ma["conformance"]["rate"], 4), round(mb["conformance"]["rate"], 4))]
    for lab, x, y in rows:
        say(f"  {lab:34}{x:>12}{y:>12}")
    say(f"  scheduler: {sch.get('accepted', '?')} certified, {sch.get('accepted_uncertified', '?')} flew uncertified, "
        f"{sch.get('rejected', '?')} rejected, {sch.get('layer_bumped', '?')} layer-bumped")

tag = "rv1"
run_name = f"{name}_px4gz_s1_x1_{tag}"
say("\nNext (PX4 flight and viewer):")
say("  docker compose -f docker/compose.yaml run --rm px4gz python3 scripts/run_twin.py "
    f"--world data/worlds/{name} --plant px4gz --missions 3 --verified --tag {tag}")
say(f"  docker compose -f docker/compose.yaml run --rm px4gz python3 scripts/fidelity_report.py runs_twin/{run_name}")
say(f"  docker compose -f docker/compose.yaml run --rm px4gz python3 scripts/audit_twin.py runs_twin/{run_name}")
gis_args = " ".join(str(g.relative_to(ROOT)).replace("\\", "/") for g in gpkgs)
say(f'  $env:CESIUM_ION_TOKEN = "<your token>"\n  python scripts/cesium_view.py runs_twin/{run_name} '
    + (f"--gis {gis_args} " if gis_args else "") + "--open")
say(f"\nDone in {time.monotonic() - t_all:.0f} s.")
