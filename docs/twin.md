# Digital twin (milestone 4.5)

Milestones 1–4 are a simulator: everything is generated at t = 0 and runs open-loop. A digital twin
adds a live link to a system that it does not control internally, a state estimate kept synchronised
with it, and a loop where the model predicts, compares and acts. This milestone builds that loop and
runs it against three plants.

## What the twin is a twin of

There is no real fleet. The "physical" side is one of:

| Plant | What it stands for | Ground truth |
|---|---|---|
| `TierAPlant` | a fleet whose dynamics differ from the planning model: configurable speed limits, GNSS-like noise (0.7 m / 0.5 m), 0.25 s link latency, injected faults | yes (used only to score the twin) |
| `Px4Plant` | PX4 v1.16.2 SITL with its built-in simulator (SIH), one instance per vehicle, flown through MAVSDK in offboard mode | PX4's own estimate |
| `ReplayPlant` | a recorded twin log, replayed in shadow mode (commands are recorded, not applied) | the log |

The twin only sees `Telemetry` samples (timestamped, noisy, late, with mission progress and a route
version) and talks back through `dispatch`, `set_route` and `cancel`. Swapping the plant does not
change a line of the twin. The same interface takes real flight logs, Remote ID (ASTM F3411) or a live
UTM feed later. The accurate claim is: a twin of PX4-in-SIH traffic, architecture-ready for real
aircraft, not a twin of real traffic.

## The loop (`swarm_sim/twin/core.py`, every 0.2 s of plant time)

1. **Ingest.** `TwinState` keeps an alpha-beta filter per vehicle and extrapolates over the link
   latency. Progress fields from a route version older than the twin's are ignored (after a replan,
   late samples from the old route are still in flight).
2. **Admit.** Requests arrive at their filing time. The scheduler's incremental `admit()` certifies a
   plan against every intent already in force (Theorem 2, as in milestone 4) and the plan is
   dispatched, or the request is cancelled. Batch FCFS is now a loop over `admit()`; milestone-4 runs
   reproduce bit for bit.
3. **Conformance.** `ConformanceMonitor` checks each estimate against the vehicle's current intent
   boxes with the Lean-verified `inside` (or the Python reference when the library is not built). A
   vehicle is flagged after 2 s of continuous misses and cleared after 2 s of hits.
4. **Replan.** A flagged vehicle is re-planned from its measured position: its old boxes are withdrawn,
   the remaining route gets fresh time windows, and the scheduler's `replan()` tries airborne holds of
   0, 10, … 120 s until the new boxes certify against everyone else (`replanned`), else flies it
   anyway and registers it (`contingent`). If the vehicle is measurably slower than the plan, its own
   measured speed is used. Not replanned: the final descent at the pad (a `landing_overrun` alert,
   which is hub sequencing, step 7).
5. **Calibrate.** `SpeedCalibrator` measures cruise ground speed (mid-leg) and climb and descent rates
   per vehicle. The fleet model is the median of per-vehicle medians over the 20 most recent
   vehicles (at least 3), so one degraded vehicle cannot drag the fleet. A drift above 3 % updates the
   planning model used for new plans, replans and predictions.
6. **Predict.** Every 10 s, `Predictor` forks a Tier A simulation from the estimated state (positions,
   velocities, waypoint progress, holds, per-vehicle speed caps, flights about to take off) and rolls
   it 60 s ahead with the same separation policy. Predicted positions at +10/30/60 s are scored
   against what happens, and predicted en-route LoS against the plant's LoS events.

With `--hubs sequence` (milestone 5) the loop also sequences arrivals: about 20 s before its approach fix, each
inbound flight gets a certified landing slot from `swarm_sim/hubs.py` (holding on a ring around the hub if
needed, ground departures moved if an arrival would otherwise hold over 60 s), logged on `/twin/arrival`.
See `docs/architecture.md` (hub sequencing).

Everything goes to `twin_log.mcap` (MCAP, the rosbag2 storage format; JSON messages):
`/twin/telemetry`, `/twin/state`, `/twin/decision`, `/twin/alert`, `/twin/replan`,
`/twin/calibration`, `/twin/prediction`, `/twin/arrival`, `/plant/truth`.

## Verification

* **Online:** conformance decisions come from the verified `inside`, and admission can use the
  verified separation check (`--verified`).
* **Offline:** `scripts/audit_twin.py` works on plan versions (each version of a flight's boxes is in
  force over [valid_from, valid_to)). Whenever two versions were in force together, the later one was
  certified against the earlier one online. The audit re-checks every such claim with the verified
  checker, clipped to the shared window. It then checks every ground-truth sample: a sample where two
  flights are in loss of separation while both are inside en-route boxes of mutually certified
  versions would contradict Theorem 2.
* **Theorem 3** (`proofs/UtmProofs/Spec.lean`, `no_los_of_deviation`; checker `separatedDev`, ABI 3)
  covers the sim-to-real gap. If each aircraft stays within (eh, ev, δ) of a point of its nominal
  volume, cylinder separation of the volumes widened by (eh, ev, δ) rules out loss of separation;
  equivalently, the nominal gaps must grow by twice the error (`sepHV_inflate_iff`).
  `scripts/fidelity_report.py` measures that error for a plant.

## Commands

```bash
python scripts/run_twin.py --world data/worlds/mini_town [--seed 2] [--rate-scale 2] [--verified]
python scripts/run_twin.py --world data/worlds/mini_town --no-faults           # matched plant
python scripts/run_twin.py --world data/worlds/mini_town --no-replan --no-calibrate   # open loop
python scripts/run_twin.py --world data/worlds/mini_town --no-faults --admit-all --policy none  # prediction benchmark
python scripts/run_twin.py --world data/worlds/mini_town --plant px4 --missions 3 --speed 1     # Tier B (px4 image)
python scripts/run_twin.py --world data/worlds/mini_town --plant replay --replay runs_twin/<run>/twin_log.mcap
python scripts/audit_twin.py runs_twin/<run>          # verified (proofs image)
python scripts/fidelity_report.py runs_twin/<run>     # Theorem 3 tracking error, Tier A vs plant, leg timing
python scripts/twin_view.py runs_twin/<run>           # -> twin.rrd; `rerun twin.rrd` (pip install rerun-sdk)
bash scripts/twin_demo.sh                             # the milestone-4.5 matrix + audits + comparison
```

The scenario knobs (plant speed limit, noise, latency, faults; PX4 vehicles and speed factor) are in
`configs/twin.yaml`.

## Disturbances in the PX4/Gazebo plant

Both options act on the autopilot's plant, so the twin must notice them from telemetry alone.

```
# steady 8 m/s wind from the west with 20 % gusts (Gazebo WindEffects, `swarm_sim.osm.wind_xml`)
python3 scripts/run_twin.py --world data/worlds/<city> --plant px4gz --missions 3 --verified --wind 8 --wind-from 270 --tag wind8
# vehicle 1 is capped to 6 m/s at plant time 100 s (a degraded motor or battery; MPC_XY_VEL_MAX)
python3 scripts/run_twin.py ... --fault slow:1:100:6 --tag slow1
# vehicle 1 loses motor 1 at 120 s (PX4 failure injection; a quadrotor will normally be lost)
python3 scripts/run_twin.py ... --fault motor_off:1:120 --tag motor1
```

`--wind-gust`, `--wind-scale` and the `plant_px4_gz.wind` / `plant_px4_gz.faults` keys in `configs/twin.yaml` give finer
control. The run's `report.json` records what was applied under `disturbances` (including faults that were refused or
never fired). Gazebo pushes only links whose model sets `<enable_wind>` and PX4's x500 does not, so a wind run
first copies the x500 models into the work directory with the flag added (PX4's files are untouched). A wind run should
always be compared with a calm run of the same flights. `motor_off` is accepted by PX4 v1.16.2 but has no effect in
its Gazebo bridge (the run stays calm; `disturbances.faults` still says `ok`), so only `slow` is a working fault there.

PX4 holds the commanded velocity, so a steady wind is absorbed by leaning into it and tracking stays perfect until the
controller saturates. `report.json` therefore also carries `plant_truth.tilt_deg` (median, 95th percentile and
maximum tilt per vehicle): compare it with a calm run of the same flights to see whether the wind acts.

## Results and limits

Results: `docs/results/milestone4_5.md`. Known limits:

* The twin is of PX4-in-SIH traffic, not of real aircraft (no wind, no GNSS degradation, no comms loss).
* Calibration targets steady mid-leg speed. For PX4, which keeps accelerating along a leg, it hunts
  between 8.4 and 8.7 m/s; fitting leg times (speed + overhead) is the better target for an autopilot.
* Shadow mode (replay) does not adopt the replans recorded in the log, so a flight replanned during the
  live run is judged against its original plan.
* Replanning only adds airborne holds. Rerouting and layer changes in the air come with hub
  sequencing (step 7) and the better scheduler.
* Prediction is checked every 10 s over 60 s. A conflict that develops in under 10 s is ORCA's job.

### Lost vehicles

If PX4 disarms a vehicle while it is at any height before its final approach (or more than 3 m above its pad during the landing) (a failsafe, a lost motor), the PX4 plant
reports it `lost`: a terminal state, like `landed`. The twin withdraws its intents (versions are closed), drops it
from the conformance monitor and carries on with the others, and the run no longer waits for it. Lost vehicles are
listed in `report.json` under `lost` and `plant_truth.lost`, and the plant logs a `LOST` line.

A vehicle that PX4 disarms on its pad before it has ever left the ground (PX4 auto-disarms a vehicle that waits too
long to take off) is re-armed, up to three times, rather than reported lost.

Each vehicle logs a status line every 30 s of plant time (phase, waypoint, height, armed, in-air) and every MAVSDK
call in the flight loop has a time-out, so a vehicle that PX4 has stopped answering shows up in the console instead of
freezing the run. A vehicle waiting for PX4 to report it armable logs why every 15 s.

A released vehicle that PX4 never reports armed within 30 s, or that is armed but still below 2 m 90 s after its
release time, is also reported lost ("never armed", "did not take off"): without this the plant counts it as flying
until the run's time limit.

PX4 telemetry samples in `twin_log` also carry `lean` (unit thrust direction, ENU) from the autopilot's attitude, for the
Cesium viewer. Runs made before this change lack it.

