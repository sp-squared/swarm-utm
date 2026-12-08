# Decisions log

**S1. Two tiers behind one `VehicleAPI`.** PX4 SITL cannot run hundreds of vehicles on a laptop, and
step 8 needs hundreds. Tier A (kinematic, PX4 limits) does the statistics; Tier B (PX4 + Gazebo)
validates a subset.

**S2. Reuse the verified MOT Docker images.** `eval` (python:3.13-slim) and `sim` (Ubuntu 26.04 + Jetty
via `infra/install_stack.sh`) are unchanged except for requirements and paths. Tier B will use
Ubuntu 24.04, because that is the pair PX4 supports with Jetty.

**S3. Operational intents as axis-aligned 4D boxes.** This follows ASTM F3548-style volumes and keeps
the checker to linear integer comparisons, which makes the proofs short and the C code trivial. The
cost is conservatism on diagonal legs, reduced by splitting legs into ≤ 100 m pieces.

**S4. Integers at the boundary (mm, ms), boxes rounded outwards.** The checker is exact on `Int`; floats
never enter verified code.

**S5. Squared distance in the spec.** This avoids `Real.sqrt` and keeps the proof to `nlinarith` on squares.

**S6. Checker without mathlib, spec with mathlib.** The compiled library depends only on Lean core
and the runtime; mathlib is needed only to check the proofs.

**S7. Two library flavours.** Lean's static runtime uses local-exec TLS, so the shared library links
`libleanshared.so` and the static archive is for executables.

**S8. LoS = 30 m horizontal and 10 m vertical; terminal LoS counted separately.** These are working
assumptions, not a standard. Hub-area conflicts belong to step 7.

**S9. Conformance is audited, not assumed.** Theorem 1 needs it, so every run reports it.

**S10. Semicircular cruise layers.** The layer depends on track angle (base 40 m, 15 m step since S11),
so opposite headings are vertically separated by construction before any policy runs.

**S11. Layer step 15 m, not 10 m.** With 10 m, opposite layers were exactly at the 10 m vertical LoS
threshold, so millimetres of altitude-tracking error produced "LoS" events between flights that were
nominally separated (32 of the 36 en-route events in the seed-1 ×1 baseline). 15 m leaves 5 m for altitude-hold error,
which real PX4 needs too. This changed the baseline numbers reported before milestone 3.

**S12. ORCA in the horizontal plane with a vertical gate.** PX4 vertical limits are 4–8× below the
horizontal ones, and the layers already separate vertically. The gate (13 m) must stay below the
layer step.

**S13. Conformance beats tactical avoidance.** The corridor is a hard constraint, plus a tangential
clip around points. When avoidance and the corridor conflict, the vehicle stays in its intent and the
loss of separation is recorded. Otherwise the strategic guarantee (Theorem 1) would silently lose its
premise.

**S14. Right of way instead of endless waiting.** A vehicle without progress for 10 s gets right of
way (priority, then index): it drops the constraint and the other vehicle takes the whole avoidance.
The rule is symmetric, so a pair always agrees. Overlapping intents then show up as recorded LoS events
for the scheduler to remove, not as 250 s hidden delays.

**S15. Audit counterexamples require conformance.** An LoS event between a certified pair counts
against Theorem 1 only if both flights were inside their intents at the time; otherwise it is
reported as `certified_but_nonconforming`, since the theorem's premise failed.

**S16. Theorem 2 (cylinder form) for scheduling and audit.** Theorem 1 needs the 3D buffer along one
axis, so certifying two layers 15 m apart would need boxes about 32 m apart vertically. Theorem 2
matches the LoS definition (30 m horizontal or 10 m vertical) and certifies adjacent layers. Both
theorems stay in the library; the ABI went to version 2.

**S17. Strategic deconfliction covers en-route boxes only.** Boxes within 40 m of the pad (take-off
and landing columns) are terminal, left to step 7. The audit reports certification over all boxes
too, and classifies LoS events where a flight was only in terminal boxes separately.

**S18. Intent tightening.** The changes and reasons are in the table in architecture.md. Each was
driven by a measured cause of ground delay, not by tuning to a target.

**S19. Emergencies are never ground-delayed.** If they can't be certified, they fly uncertified and
are counted. Every en-route LoS event left under the scheduler involves one of them. Next: pre-empt
lower-priority flights instead.

**S20. Reject rather than fly uncertified (non-emergency).** After 900 s without a certified plan,
a delivery or inspection is rejected. Throughput lost is reported as rejections.

**S21. The search is untrusted; the audit is not.** The scheduler searches with a vectorised Python
reference for speed. Every accepted plan is re-checked by the Lean-verified checker in the audit, and
a test checks that a verified-checker search makes identical decisions.

## Milestone 4.5: digital twin

**S22. The twin never reads a simulator's internals.** It sees timestamped, noisy, late `Telemetry`
and acts through `dispatch` / `set_route` / `cancel`. Tier A, PX4 and a replayed log are interchangeable
plants. Ground truth stays inside sim plants and is used only to score the twin afterwards.

**S23. Tier A as the stand-in plant, with a deliberate mismatch.** The plant's fleet is limited to
8.5 m/s while the planner assumes 10 m/s cruise (a payload variant or a configuration mismatch), one
vehicle drops to 4 m/s at t = 600 s, and telemetry has 0.7 m / 0.5 m noise and 0.25 s latency. This
is a scenario assumption (`configs/twin.yaml`), chosen so that the twin has something to detect,
learn and correct. `--no-faults` gives the matched control.

**S24. Tier B is PX4 SIH, flown with the same guidance as Tier A.** PX4 v1.16.2's built-in simulator
needs no Gazebo and runs headless and faster than real time. The bridge runs the shared waypoint logic
(`sim.follow`) and guidance law and sends PX4 offboard velocity setpoints, so a Tier A vs Tier B
difference is the autopilot (controllers, estimator, SIH dynamics), not the mission logic. PX4's LAND
mode does the final touchdown. Gazebo stays for rendering and sensors (milestone 6).

**S25. Conformance online, on estimates, with the verified checker.** The monitor uses the Lean
`inside` on filtered estimates (2 s to flag, 2 s to clear, to ride out noise at box faces). An estimate
below ground is clamped to 0. The offline audit re-judges conformance on ground truth.

**S26. Replan = withdraw, then re-certify from the measured position.** Airborne holds of 0–120 s are
tried until the new boxes certify against every other flight's boxes in force; otherwise the flight is
`contingent` (flown, registered, counted). If still non-conforming after the 20 s cooldown, the twin
tries again. Not replanned: the final descent at the pad (`landing_overrun`, hub sequencing).

**S27. Calibration is one vote per vehicle.** Fleet speeds are the median of per-vehicle medians over
the 20 most recent vehicles (at least 3). A first version used one pooled median, and in light traffic a
single degraded vehicle pulled the fleet model to 4 m/s, after which every healthy flight ran early
against its plan. A vehicle measurably slower than the model (> 3 %) is replanned and predicted with its
own speed. Lift-off lag (release to 0.5 m) is calibrated the same way when it exceeds 1 s.

**S28. Prediction forks Tier A from the twin's state.** Positions, velocities, waypoint progress,
holds, per-vehicle speed caps and imminent take-offs seed a 60 s rollout every 10 s with the same
separation policy. Scored against what happens: position error at +10/30/60 s, and LoS recall
(with lead time) and precision against the plant's en-route LoS events. The prediction benchmark
disables strategic deconfliction (`--admit-all`) and ORCA, otherwise there are no conflicts to predict.

**S29. Plan versions are the unit of audit.** Every admission and replan registers a version with its
validity window. Two versions in force together were checked online by whichever came later; the
audit re-checks each such claim with the verified checker over the shared window, then checks every
ground-truth sample.

**S30. Theorem 3 (deviation bounds) makes the fidelity gap a certificate.** Measured tracking error
(eh, ev, δ) of a real autopilot against its plan, plus cylinder separation of the plan boxes widened by
that error, implies no loss of separation (`no_los_of_deviation`, checker `separatedDev`, ABI 3).

**S31. MCAP for the log, Rerun for 3D, both optional at the edges.** MCAP is rosbag2's storage format,
readable without ROS (and by Foxglove). The Rerun SDK is 175 MB, so it is not in the images: export runs
anywhere `rerun-sdk` is installed, including natively on Windows.

**S32. PX4's take-off ramp is a model parameter, not a bridge hack.** Lift-off comes ~3.9 s after the
release time even when the vehicle is pre-armed (PX4 `MPC_TKO_RAMP_T` = 3 s plus spool-up), which uses
most of the 5 s timing slack. `IntentParams.takeoff_s` (default 0, so milestone 4 is unchanged) holds
the pad for that long; the twin calibrates it, and `--prior` starts a session from an earlier one's
calibration.

## Milestone 5: hub sequencing

**S33. Under 30 m / 10 m, a compact hub is one runway.** Every pad of both mini_town hubs is within 30 m
of every other (8 m spacing), so two simultaneous operations at a hub are a loss of separation unless
they are 10 m apart vertically. The milestone does not relax the standard inside the terminal area;
it sequences the hub, and measures what a spread layout (40 m pads) buys.

**S34. Departures strategic, arrivals tactical.** A departure's pad climb is known at admission with a
5 s slack, so the scheduler certifies it with the rest of the plan (and may pick another pad). An
arrival's timing is known only near the end of a flight (slack 5 s + 2 s/min), so certifying it at
admission would reserve the hub for minutes. Inbound flights end their strategic plan at an approach
fix 100 m out on the inbound bearing and ask the hub sequencer for a landing slot ~20 s before it.

**S35. Holding on a ring, descending outside the hub.** Holding points sit on the ring every 60 deg at
25 m or 40 m. The ring radius must keep a holding box (20 m buffer) 30 m clear of every pad column (5 m
buffer): farthest pad + 55 m, so 66 m for the compact hubs but 100 m for the spread layout, whose outer
pads are 45 m out. A first run with a 70 m ring had a quarter of the spread layout's arrivals fail,
because every descent on the ring conflicted with departures from the outer pads. All milestone-5 runs
use 100 m, so every layout flies the same missions. Arrivals
descend on the ring and cross to the pad at 25 m: a landing occupies the hub column for ~17 s instead of
30-80 s from the cruise layers (descent is 1.5 m/s). Every candidate route is checked for building
clearance.

**S36. Terminal boxes use a 5 m lateral buffer.** The 20 m en-route buffer made a pad column 40 m wide,
so no two pads (even 32 m apart) could ever operate together, and ring holding points 36 deg apart
conflicted. PX4 tracked its plan within 3.5 m (p99) once calibrated (milestone 4.5), and Theorem 3 is
what licenses sizing buffers from measured tracking error. Default unchanged (milestone 4 reproduces).

**S37. Arrival priority over ground departures.** A drone on the ground waits for free; one in the air
burns battery. If no landing slot needs at most 60 s of holding, departures not yet airborne (and not
within 5 s of lift-off, and not emergencies) may be moved: the sequencer ignores their bookings, and the
twin re-admits each displaced departure for a later slot.

**S38. Never fly into the hub uncertified while there is battery to wait.** A flight with no slot at the
fix holds there (outside the terminal area, registered so later plans avoid it) and retries every 5 s; it
lands uncertified (`contingent`) only after 300 s in total. Early versions gave up after one search and
flew the strategic approach into a busy hub, which caused most of the remaining terminal LoS.

**S39. Theorem 4: the registry protocol keeps the fleet separated.** Withdraw, check against every other
flight with `separatedHV`, register as certified only if all pass; force-register what must fly anyway;
prune expired boxes. Proved in Lean that any sequence of these keeps every pair of certified boxes from
different flights cylinder-separated, so with Theorem 2, two flights inside certified boxes are never in
LoS. A first version of the model had no forced entries, which the Python registry has (uncertified
emergencies, contingent landings); the model was extended rather than the claim left too strong. The Python implementation follows the protocol and
is tested and audited, not extracted.

## Milestone 5.5: landing reservations

**S40. Why arrivals went contingent: they were never promised a landing.** Instrumenting every failed final
attempt at x2 (compact seed 1, spread seed 2) showed that none failed after holding: all 20 went contingent at
their first attempt at the fix, with no landing slot and no free holding box anywhere on the ring. The
blocking boxes were departures climbing out through the arrival's corridor and flights inbound on the same
bearing, all certified at admission against a plan whose landing was not. Under S34 a departure is admitted
against the airspace an arrival will need minutes later without knowing it, so by the time the arrival asks,
the terminal area can be full. Holding stacks or longer leads would not fix that; the arrival has to be part of
the strategic plan.

**S41. Certify the planned arrival at admission as a reservation (`terminal="reserve"`).** The whole plan,
approach fix to pad, is certified when the request is admitted, with the usual growing time slack; no flight
is launched without a landing it can fly. The sequencer still looks for a tactical slot ~20 s before the fix
(tighter windows, other pads and holding points). If none certifies, the flight keeps its reservation
(`reserved`) instead of holding or landing uncertified. Reservation rows are marked in the registry so that
an emergency can displace them; the displaced flight falls back to tactical sequencing (S34) and a new plan
version records that its arrival is no longer certified. This reverses S34's choice for arrivals: at x2/x5 the
cost in reserved hub time, which S34 expected, is real (below) and is the price of having no contingent
arrivals. `terminal="sequence"` (milestone 5) is unchanged and reproduces bit for bit.

**S42. Tactical plans start now.** A plan made from the measured position at time `now` only claims the
airspace from `now`; its first box used to extend 5 s of slack into the past and "conflict" with flights that
had already passed. With reservations, tactical boxes are clipped to start at `now`. The audit already checks
each version only from its `valid_from`; versions are in force on `[valid_from, valid_to)`, and the audit now
treats that interval as half-open (a flight that landed at t and one admitted at t were counted as concurrent
at the single instant t).

**S43. Emergency priority, bounded.** An emergency that cannot be certified as filed may move departures still
on the ground (as arrivals may, S37), displace the landing reservations of airborne flights that have not yet
started sequencing, and wait up to 30 s on the ground (`priority_max_delay_s`; emergencies otherwise never
wait, S19). If that still certifies nothing it flies uncertified as before. The displacement is modelled in
Theorem 4 as a removal (`drop`) followed by an ordinary checked admission, which is what the implementation's
result equals.

**S44. Rejected options.** Periodically re-certifying conforming flights from their measured state (tighter
slack on the rest of the plan) added 2-8 % throughput at x5 in a one-seed trial and was dropped. Admitting
without a reservation when none exists within the ground-delay limit (`reserve_fallback`) is kept as an
option, not the default: it recovers throughput but brings back flights that can go contingent.

## Vision sensing (from the detection benchmark)

**S50. The camera model is parameterised by measured numbers, not fitted ones.**
`swarm_sim/sensing.py` turns `docs/results/detect.md` into a neighbour model for ORCA
(`--sensing vision`): frame rate and end-to-end latency come from the measured yolo26n row
(default INT8 — same latency as FP32, thermally stable over 10 min), per-frame detection
probability is the measured zero-shot recall binned by apparent target size (pixel area, mapped
to range through a 640 px reference camera of configurable FOV), and tracks follow a
ByteTrack-style confirm/coast. A camera cannot read Remote ID, so vision targets get no priority
and no stall state: 50/50 ORCA share, never right of way. The low-altitude and terminal-area
target exclusions match the broadcast model, so hub sequencing (milestone 5) is unaffected.
The broadcast default is unchanged and reproduces earlier milestones bit for bit. The twin's
prediction rollouts fork the fleet but not the sensor state, so vision sensing is Tier A only for
now. (The step-3 mixed-perception work refined this: see S51.)

## Non-cooperative intruders and mixed perception

**S51. Cooperation and control are the same flag; Remote ID and the camera are separate
channels.** A mission is `cooperative` (default) or not (`generate_intruders`: straight boundary-
to-boundary crossings at a random cruise altitude, Poisson-released, route still clearing
buildings and no-fly zones — uncooperative, not suicidal). A non-cooperative vehicle runs no DAA
and avoids nobody (`cooperative` in the policy ctx removes it from the controlled set), broadcasts
no Remote ID (invisible to the broadcast neighbour model), and files no intent (appended after
scheduling; excluded from intents.json, conformance and strategic-conflict metrics; LoS events
involving one are tagged `intruder`). Perception in `OrcaPolicy` is then per target and per
channel: with `broadcast_rid` (default), cooperative targets arrive as perfect Remote ID truth
and only non-cooperative ones come through the camera; `broadcast_rid: false` models a world
without Remote ID, where everything is camera-tracked. Two camera-target rules follow from the
physics: the avoidance share is 50/50 only against a cooperative (reciprocating) target — an
intruder takes none of the avoidance, so the controlled vehicle takes it all — and the default
camera system is a 360 deg array (`coverage_deg`), because a body-fixed forward camera loses the
threat exactly when the vehicle dodges sideways (observed in testing: the track dropped mid-dodge
and the pair collided). Findings from the first intruder sweep (mini_town, seed 1, 120 intruders/h,
x1 demand): 8 of 9 en-route LoS involve intruders; 5 of those are intruder-intruder pairs, which
nothing in the fleet can prevent; and the coop-intruder events are insensitive even to a
near-perfect detector (recall 0.5-0.9), because the encounters happen during the delivery's final
descent, where the vertical profile is fixed and the 15 m conformance corridor caps the lateral
dodge — horizontal ORCA cannot protect a descending vehicle. Camera DAA needs a
descend-only-when-clear rule or a vertical dimension before it can help there; that is step 4.

**S52. Descend-only-when-clear, with transit when it is too late.**
`OrcaParams.descend_inhibit` (default false, so milestone runs reproduce) holds altitude on a
descending leg while a perceived threat is predicted to conflict with the descent column
(horizontally inside h_sep + h_margin of the leg, vertically inside v_sep + v_margin of the
planned altitude band, over the descent time plus 10 s lookahead). The hold is bounded by
`inhibit_max_s` (120 s), then the vehicle descends anyway (`descent_forced`), the hub sequencer's
land-anyway trade. The first version made things *worse*: a late camera detection fires the hold
after the vehicle has already entered the threat's vertical band, and freezing there prolongs the
loss of separation that descending through would have ended sooner — in the mini_town sweep two
events went from 6.4 m / 16.6 m minimum distance with broadcast to 6.0 / 7.1 with the naive hold.
So the rule only holds when the vehicle is still outside the threat's band; inside it, it transits
(`descent_transit`) and ORCA dodges horizontally. With that fix, vision + inhibit is never worse
than broadcast on the seed-1 sweep and improves the two fixable events (16.6 -> 19.0 m, 17.0 ->
19.9 m), but the five coop-intruder events still count as LoS: detection comes too late (zero-shot
recall) or the threat already sits inside the cruise band, where holding is LoS too. The cost side:
every hold and dodge is nonconformance by construction (rate 0.997 vs 1.0 broadcast), and the
tuned-recall what-if *adds* an event by provoking a dodge into a third party — more avoidance is
not fewer conflicts. The vertical dimension followed in step 5 (S54): it widens passes but does
not move counts, so detection range remains the open lever.

**S54. Vertical escape — against camera-tracked intruders only — widens passes but does not
prevent them.** `OrcaParams.vertical_escape` (default false, so milestone runs reproduce) adds
the deferred vertical dimension from S52: when a perceived conflict is horizontally unfixable
(predicted miss under h_sep + h_margin over `tau_s`, capped by the conformance corridor) and the
predicted vertical gap stays under v_sep + v_margin, the vehicle climbs or descends
`escape_clear_m` (13 m) away from the threat's dz, holds that altitude until the conflict clears,
and resumes its route. A candidate level is vetoed by any perceived traffic within
r + escape_margin (45 m) sitting in its band, by the ceiling, or when descending by
max(escape_floor 25 m, building top + 13 m); both vetoed is counted as `escape_blocked` and
horizontal ORCA alone carries the avoidance. Conflicts count only against NON-COOPERATIVE
perceived threats (camera tracks, ghosts included) — a measured decision, not a precaution. The
first version fired against cooperative conflicts too, and the sweep showed the harm: 57 escape
activations per run at 0 intruders/h dragging vehicles off their intent boxes (seed-1 conformance
1.00 -> 0.94), inhibit counters 4x higher, and coop-intruder events 3.2 -> 3.6 at 120/h broadcast
(escape maneuvers moved cooperative traffic into intruder encounters). The mechanism is reciprocal
escape: a cooperative pair escapes away from each other, doubling the displacement and undoing the
scheduler's strategic separation (a climbing and a descending vehicle both escape-climbing past
each other at 27.6 m horizontal). Restricted to intruders, every broadcast row reproduces the
escape-off table bit-for-bit (escapes = 0) and conformance is back to 1.00, while the escape fires
16.6 (vision) to 58.2 (tuned) times per run at 120 intruders/h. What it buys: coop-intruder
minimum distance 10.0 -> 11.4 m vision, 9.3 -> 13.0 m tuned (worst seed 3.7 -> 7.5). What it does
not buy: counts — 2.6 -> 2.8 vision, 3.2 -> 3.2 tuned, both inside noise. The residual counts are
bounded by detection range and confirmation time and by blocked vetoes (both candidate levels
busy 4.6 times per run vision, 13.4 tuned), not by maneuverability — the S52 ordering inverts:
detection range, not the vertical dimension, is the next lever. (One correction surfaced on the
way: the coop-coop LoS events on seeds 1 and 3 exist in the escape-off runs as well — identical
seeded missions — the earlier table simply never aggregated them.)

**S55. Detection range and confirmation time are not the lever: perfect detection buys nothing.** S54
left detection range as the next lever; `scripts/sweep_detection.py` tests it (35 cells x 6 paired seeds,
120 intruders/h, ORCA + descend_inhibit + vertical_escape, `docs/results/detection_sweep.md`). Two bounds
bracket the camera: **blind** (detects nothing) and **oracle** (every intruder within 250 m detected every
frame, 50 ms latency, confirmed at once). Coop-intruder events per run: blind 2.83, baseline camera 2.33,
oracle 2.67; paired oracle - blind -0.17 [-0.60, +0.26] — across six seeds perfect sensing removes one event
in total. All 20 zero-shot camera cells (R16 8-160 m x confirm 1-5) lie between 2.17 and 2.83 and every
paired interval against the baseline spans 0; tuned recall adds escape maneuvers (60-88 per run against 16)
and no fewer events. The reason is in the events themselves (`scripts/event_warning.py` on the oracle cell):
all 16 had at least 11.5 s of warning between the intruder coming within 250 m and the loss of separation
(median 19.8 s), and in 7 of 16 the cooperative vehicle was moving under 5 m/s horizontally (climbing,
descending or holding, where the corridor-capped dodge has no authority). The limit is the avoidance
envelope, not perception: horizontal authority inside the conformance corridor, vehicles that cannot move
sideways, and a scheduler that never sees intruders. These are hypotheses for the next experiment, not
results. What the confirmation window does cost is nuisance maneuvering: with 0.05 ghosts per frame,
confirm = 1 produces 872 escapes per run (457 blocked) against 23 at confirm = 2, with the event count
unchanged.

Two corrections on the way, both worth remembering. (1) Plain `broadcast` sensing is not an upper bound:
intruders have no Remote ID and `orca.py` builds its neighbour tree from cooperative vehicles only, so
broadcast and blind are identical for intruders (2.83 events, 12.2 m minimum distance, both); the oracle cell
is the real bound. (2) `hfov_deg` is not a range knob: the recall table is one constant (8 %) for every
target under 16 px, so R16 only moves where the larger-size bins begin and the effective detection range is
`max_range_m` (median intruder confirmation at 130-165 m for confirm 1-3 whatever R16 is). A track also
confirms after `confirm_frames` total detections before it is dropped, not consecutive ones as the
`VisionParams` comment says; left unchanged because it would move the milestone results. Power: about 2.7
events per run over 6 seeds gives paired intervals of roughly ±0.9, so only effects above about one event per
run (35 %) are excluded; one world, one intruder rate.

## Milestone 6: Gazebo and visualization

**S45. Gazebo Harmonic on Ubuntu 24.04 for Tier B, not Jetty.** PX4 v1.16.2's `px4-rc.gzsim` requires gz-sim >= 8
and its `Tools/setup/ubuntu.sh` installs gz-harmonic on 24.04; its gz bridge builds against gz-transport 13 or 14.
So Tier B gets its own image (`gz`: 24.04 + Harmonic) and `px4gz` builds PX4 on top of it, copying only the Lean
runtime (`libleanshared.so`) from `proofs` (also 24.04) so `--verified` still works. The 26.04 + Jetty `sim`
image stays for the ROS stack shared with the MOT repo.

**S46. One scene model, several viewers.** `swarm_sim/viz/scene.py` turns a twin run into frames (estimates with
conformance, truth, predictions, intent boxes in force, events), fed from the finished log or live. Gazebo,
Foxglove and Rerun draw those frames instead of each re-reading the log, so the viewers cannot disagree about
which boxes were in force when. The viewer reads the log, never the simulator, and works for every plant
(Tier A, PX4-SIH, PX4-Gazebo, replay) and every past run.

**S47. Vehicles as models, overlays as markers, video by stepping.** Gazebo camera sensors render server
entities, not GUI markers, so vehicles are spawned models (a green and a red one each, one parked below ground:
no run-time material changes) and intent boxes are markers (GUI only). Video is made from a paused world stepped
by one camera period per frame, so it is identical on a laptop's CPU renderer and a GPU.

**S48. In Gazebo, vehicles come and go.** With SIH every instance boots at t = 0 and vehicles never meet. In
Gazebo they share a world: a vehicle is spawned 45 s before its filed release at its filed pad once the pad is
clear, and removed after landing (a returning delivery would otherwise block a pad for good). The plant clock
becomes the world's sim time. A pad changed at admission after the spawn is not hidden: the vehicle takes off
where it stands and the twin flags it.

**S49. The live link is one-way.** `--gz-publish` puts the twin's log messages and plan versions on a gz topic
for the viewer. Nothing comes back, so S22 (the twin never reads a simulator's internals) still holds with
Gazebo in the loop.

