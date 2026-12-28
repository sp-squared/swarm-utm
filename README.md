# Civilian Drone Swarm Simulation

Decentralized multi-drone traffic management for high-density civilian operations (delivery,
emergency, inspection), with machine-checked separation guarantees.

| Plan step | Status | Where |
|---|---|---|
| 1. Civilian environment | done | `swarm_sim/osm.py`, `scripts/osm_to_world.py` (OSM → airspace + Gazebo Jetty SDF) |
| 2. Delivery / emergency / inspection missions | done | `swarm_sim/missions.py` (Poisson demand, priorities) |
| 3. Multiple routes | partial | semicircular cruise layers + clearance-checked out-and-back; alternatives are milestone 2 |
| 4. Autonomous separation | done (milestone 3) | `swarm_sim/orca.py`: decentralized ORCA with corridor, priority and right-of-way rules |
| 5. Traffic scheduling | done (milestone 4) | `swarm_sim/scheduler.py`: FCFS strategic deconfliction (ground delay + layer changes) |
| 6. Detect / avoid conflicts | done | strategic: scheduler gated by Theorem 2; tactical: ORCA; verified audit (`scripts/audit_run.py`) |
| 7. Shared landing hubs | done (milestones 5, 5.5) | `swarm_sim/hubs.py`: approach fixes, certified landing slots with ring holding, arrival priority; landing reservations at admission, emergency priority; compact vs spread layouts; Theorem 4 |
| 8. Stress tests | ready | `run_tier_a.py --rate-scale` |
| 9. Centralized vs decentralized | not started | both will be `SeparationPolicy` + scheduler variants on the same runs |
| Gazebo + visualization (milestone 6) | done (Docker Desktop, CPU) | PX4 x500s in the OSM world in Gazebo Harmonic (`--plant px4gz`); 3 vehicles flown, conformance 1.0, verified audit consistent; viewer with headless video and a live link (`scripts/gz_view.py`), Foxglove export; `docs/visualization.md` |
| Digital twin (milestone 4.5) | done | `swarm_sim/twin/`: telemetry → state → verified conformance → replan / calibrate / predict, against Tier A, PX4 SITL or a replayed log; Theorem 3 (`docs/twin.md`) |
| CesiumJS viewer | done (replay and live) | `swarm_sim/cesium/`, `scripts/cesium_view.py`, `run_twin.py --cesium`: drone poses over a WebSocket to a browser page with Google Photorealistic 3D Tiles and Cesium OSM Buildings; `docs/cesium.md` |
| Godot viewer | started (replay and live) | `godot/`: Godot 4 project, the same WebSocket feed as the CesiumJS page, drawn on streamed open terrain (AWS Terrain Tiles, no key); drones, trails, predictions, hubs, no-fly volumes, intent boxes, OSM buildings, GIS layers, replay keys; optional 1 m USGS 3DEP ground (`scripts/build_dem_tiles.py`), height-map collision and Gaussian splats placed by lat/lon (GDGS); `docs/godot.md` |
| GIS workflow | done | `swarm_sim/gis/`, `scripts/gis_workflow.py`: runs -> GeoPackage, Moran's I / Gi* hot spots, exposure, road-vs-drone, web map; `docs/gis.md` |
| Detection benchmark | harness done; Jetson runs pending | `detectbench/`: YOLO26n/s + RF-DETR Nano at FP32/INT8 on a Jetson Orin Nano — p50/p95/p99 per stage and end to end, zero-shot mAP@50 + size-binned recall, INT8 cost, 10-min sustained (throttling), peak memory; `docs/detect_bench.md` |

## Common tasks

`make help` lists everything. The usual ones:

```bash
make install     # pip install -e . plus ruff and mypy (pyproject.toml)
make test        # build the mini_town world if missing, then pytest (native Python)
make lint        # ruff on swarm_sim, detectbench, scripts, tests
make typecheck   # mypy on swarm_sim
make check       # lint + typecheck + test: what CI's python job runs
make demo        # OSM -> world -> Tier A comparison runs (scripts/demo.sh)
make docker-test # the same tests in the eval image
make proofs      # Lean proofs, C library, FFI tests (Docker)
```

CI (`.github/workflows/ci.yml`) runs two jobs on every push and pull request: `python` (ruff, mypy, pytest, with the
mini_town world built from the fixture) and `proofs` (the Docker `proofs` image: `lake build`, `scripts/check_axioms.sh`
which fails on any `sorry` or non-standard axiom, the C library, and the FFI tests, which fail instead of skipping there).

## Quick start (Docker Desktop, from the repo root)

```bash
docker compose -f docker/compose.yaml build eval proofs
docker compose -f docker/compose.yaml run --rm eval                 # Python tests (the FFI test file skips here)
docker compose -f docker/compose.yaml run --rm eval bash scripts/demo.sh
docker compose -f docker/compose.yaml run --rm proofs               # Lean proofs, C library (ABI 3), FFI tests, twin audit test
docker compose -f docker/compose.yaml run --rm proofs bash -c \
  "for r in runs/mini_town_*_s*; do python3 scripts/audit_run.py \$r; done"
```

`eval` and `sim` reuse the images already verified on the MOT repo (same bases, same
`infra/install_stack.sh`). `proofs` is Lean 4.36.0 + mathlib v4.36.0. `px4` (milestone 4.5) is PX4 v1.16.2
SITL + MAVSDK built on the proofs image.

Digital twin (milestone 4.5, `docs/twin.md`):

```bash
docker compose -f docker/compose.yaml build px4                      # builds proofs first; PX4 build ~10-25 min
docker compose -f docker/compose.yaml run --rm eval bash scripts/twin_demo.sh   # Tier A plant matrix (~40 min)
docker compose -f docker/compose.yaml run --rm proofs bash -c \
  "for r in runs_twin/mini_town_tier_a*; do python3 scripts/audit_twin.py \$r; done"
docker compose -f docker/compose.yaml run --rm px4 python3 scripts/run_twin.py --world data/worlds/mini_town \
  --plant px4 --missions 3 --speed 1 --verified --tag session1
docker compose -f docker/compose.yaml run --rm px4 python3 scripts/fidelity_report.py runs_twin/mini_town_px4_s1_x1_session1
pip install rerun-sdk && python scripts/twin_view.py runs_twin/<run> && rerun runs_twin/<run>/twin.rrd   # 3D, on Windows
```

Gazebo and visualization (milestone 6, `docs/visualization.md`):

```bash
docker compose -f docker/compose.yaml build px4gz                   # builds gz + proofs first; PX4 with its gz bridge
docker compose -f docker/compose.yaml run --rm px4gz python3 scripts/run_twin.py --world data/worlds/mini_town \
  --plant px4gz --missions 3 --verified                              # PX4 x500s flying the OSM town in Gazebo
docker compose -f docker/compose.yaml run --rm gz python3 scripts/gz_view.py runs_twin/<run> --launch \
  --record runs_twin/<run>/gazebo.mp4                                # any twin run as a Gazebo video (headless)
python scripts/foxglove_export.py runs_twin/<run>                    # 3D + event log + plots for Foxglove
```

Hub sequencing (milestone 5):

```bash
docker compose -f docker/compose.yaml run --rm eval bash scripts/hubs_demo.sh         # 63 runs, ~2-3 h
docker compose -f docker/compose.yaml run --rm proofs bash -c \
  "for r in runs_twin/mini_town_tier_a*fix_* runs_twin/mini_town_tier_a*hub{seq,res}*; do python3 scripts/audit_twin.py \$r > /dev/null && echo ok \$r; done"
```

`--hubs sequence` is milestone 5 (tactical landing slots only); `--hubs reserve` adds landing reservations at
admission (milestone 5.5), `--reserve-fallback` admits without one instead of rejecting.

Detection benchmark (Jetson Orin Nano, `docs/detect_bench.md`):

```bash
JETSON_HOST=jetson.local bash scripts/jetson_push.sh -- bash scripts/jetson_preflight.sh
# on the Jetson:
docker compose -f docker/compose.yaml --profile jetson build detect
docker compose -f docker/compose.yaml --profile jetson run --rm detect bash scripts/detect_demo.sh
```

Godot viewer (optional, `docs/godot.md`): open `godot/project.godot` in Godot 4.8, start a feed
(`python scripts/cesium_view.py runs_twin/<run>`, or `run_twin.py ... --cesium`), press Play. No Cesium ion token needed.

GIS workflow (optional, `docs/gis.md`): any Tier A run becomes georeferenced layers (GeoPackage, UTM), hot-spot and
exposure maps, a road-vs-drone network comparison, and a Leaflet web map. It does not touch the simulator.

```bash
pip install -r requirements-gis.txt
python scripts/gis_workflow.py runs/mini_town_none_s1_x5 runs/mini_town_orca-fcfs_s1_x5   # or: make gis
```

## Results

Headline numbers (mini_town, seeds 1-3); tables, per-run data and figures are in [`docs/results/`](docs/results/README.md).

* **Separation:** with the FCFS scheduler no loss of separation occurs between two certified flights (36 runs, zero audit
  counterexamples). The cost is ground delay, and at x5 demand 17 % rejections.
* **Hubs:** sequencing and landing reservations cut terminal-area conflicts by 94-98 %; Theorem 4 covers the registry protocol.
* **Digital twin:** the full twin reaches conformance 0.9989 (open loop 0.9809) and cuts 60 s prediction error from
  49 m to 3 m (p95); all 29 twin runs pass the verified audit.

## Layout

```
swarm_sim/   osm, vehicle (Tier A fleet + VehicleAPI), missions, intents, sim, orca, scheduler, hubs, metrics, plot
swarm_sim/twin/  telemetry (plants: Tier A, replay), px4 (PX4 SITL via MAVSDK), px4_gz (PX4 SITL in Gazebo),
             state (estimation, conformance, calibration), core (the loop, prediction), log (MCAP), figures
swarm_sim/viz/   scene (frames of a twin run, finished or live), foxglove (MCAP export), schemas (Foxglove's)
swarm_sim/gz/    models, transport (bindings + CLI, clock), view (frames -> Gazebo), record (video), live, launch
detectbench/     detection benchmark: backends (TensorRT/ONNX/PyTorch), decode, pipeline (resize ->
             normalize -> infer -> decode -> ByteTrack), latency, sustained, accuracy, dataset,
             monitor (tegrastats), report
proofs/      Lean: UtmChecker.lean (executable Int checker) + UtmProofs/ (spec, theorems 1-3, refinement, registry: theorem 4)
runtime/     C shim + header + Makefile → libutm_checker.{so,a}; ctypes binding utm_checker.py
scripts/     osm_to_world, run_tier_a, audit_run, compare_policies, demo.sh;
             run_twin, audit_twin, fidelity_report, twin_view (Rerun), compare_twin, twin_demo.sh;
             compare_hubs, hubs_demo.sh; gz_view (Gazebo), foxglove_export;
             detect_export, detect_latency, detect_sustained, detect_accuracy, detect_report,
             detect_demo.sh, jetson_push.sh, jetson_preflight.sh
configs/     tier_a.yaml, twin.yaml, hubs_mini_town.yaml, detect_bench.yaml
docker/      eval, proofs, px4 (PX4 SITL + MAVSDK), sim (Gazebo Jetty), gz (24.04 + Gazebo Harmonic),
             px4gz (PX4 + Gazebo bridge) images + compose
godot/       Godot 4 viewer: streamed open terrain + the twin feed (scripts/swarm/), tests/run_tests.gd
docs/        architecture, twin, visualization, cesium, godot, proofs, osm, decisions, detect_bench
docs/results/  index and per-milestone tables (milestone4, milestone4_5, milestone5, milestone5_5, detect)
Makefile     test, lint, demo, docker and proof targets (make help)
```

See `docs/architecture.md` for the two-tier design and milestones and `docs/proofs.md` for exactly
what is proven and what is trusted.
