class_name SwarmBench
extends Node
## Frame-rate check for large swarms, with no twin running:
##   godot --path . -- --swarm-bench=200 [--duration=30] [--report=path.json] [--preset=p51]
##
## Feeds SwarmView a made-up swarm (drones on circles at several heights,
## climbing and turning, a tenth parked on the ground, a few non-conforming)
## at 10 frames a second, the way a replay does, while the camera circles
## over it. The terrain loads for WARMUP_S, then the frame rate is measured
## for BASE_S with no drones and for `duration` with them, with V-Sync off so
## the numbers show the headroom. Prints a JSON report and RESULT PASS or FAIL:
## pass when every drone is drawn and, unless headless, the average frame rate
## with drones is at least 90 % of the rate without.

const WARMUP_S := 5.0
const BASE_S := 10.0
const FEED_HZ := 10.0

var count := 200
var duration := 30.0
var report_path := "user://swarm_bench.json"

var link: SwarmLink
var view: SwarmView
var camera: FlyCamera
var streamer: TerrainStreamer

var _t := 0.0
var _feed_timer := 0.0
var _sim_t := 0.0
var _origin := Vector3.ZERO
var _phase := "warmup"
var _base_ms: Array[float] = []
var _swarm_ms: Array[float] = []
var _script_us: Array[int] = []
var _max_drawn := 0
var _max_labels := 0


func setup(p_link: SwarmLink, p_view: SwarmView, p_camera: FlyCamera, p_streamer: TerrainStreamer) -> void:
	link = p_link
	view = p_view
	camera = p_camera
	streamer = p_streamer
	camera.autopilot = true
	Engine.max_fps = 0
	DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
	var hello := synthetic_hello(streamer.frame.center_lat, streamer.frame.center_lon)
	link.hello = hello
	link.hello_received.emit(hello)
	print("Swarm bench: %d drones, %.0f s warm-up, %.0f s without drones, %.0f s with them, report -> %s" % [
			count, WARMUP_S, BASE_S, duration, report_path])


## A hello for the made-up world, centred where the terrain already is.
static func synthetic_hello(lat: float, lon: float) -> Dictionary:
	return {"type": "hello", "world": "swarm-bench", "origin": {"lat": lat, "lon": lon}, "ceiling_m": 120.0,
			"bounds_m": [-600, -600, 600, 600], "mode": "bench", "fps": FEED_HZ, "span": [0.0, 0.0],
			"hubs": [], "no_fly": []}


## Frame message for n drones at sim time t, in the server's format
## (swarm_sim/cesium/protocol.py): position, velocity, yaw, ok, no lean (as a
## Tier A run), so tilt comes from the change in velocity.
static func synthetic_frame(n: int, t: float) -> Dictionary:
	var veh: Array = []
	for i in n:
		var r := 80.0 + float(i % 25) * 20.0
		var ang0 := float(i) * 2.399963 # golden angle, so drones spread out
		if i % 10 == 9: # parked on the ground
			veh.append({"id": i, "p": [r * cos(ang0), r * sin(ang0), 0.0], "v": [0.0, 0.0, 0.0], "yaw": null, "ok": true})
			continue
		var speed := 8.0 + float(i % 7)
		var w := speed / r * (1.0 if i % 2 == 0 else -1.0)
		var a := ang0 + w * t
		var z := 30.0 + float(i % 6) * 12.0 + 8.0 * sin(t * 0.2 + float(i))
		var vz := 1.6 * cos(t * 0.2 + float(i))
		var vx := -r * w * sin(a)
		var vy := r * w * cos(a)
		veh.append({"id": i, "p": [r * cos(a), r * sin(a), z], "v": [vx, vy, vz], "yaw": atan2(vy, vx),
				"ok": i % 23 != 5})
	return {"type": "frame", "t": t, "veh": veh, "ev": []}


func _process(delta: float) -> void:
	_t += delta
	_orbit_camera()
	if _phase == "warmup":
		if _t >= WARMUP_S:
			_phase = "base"
		return
	if _phase == "base":
		_base_ms.append(delta * 1000.0)
		if _t >= WARMUP_S + BASE_S:
			_phase = "swarm"
			_feed()
		return
	if _phase != "swarm":
		return
	_feed_timer -= delta
	if _feed_timer <= 0.0:
		_feed()
	# Skip the first second with drones: the trails and labels start up then.
	if _t >= WARMUP_S + BASE_S + 1.0:
		_swarm_ms.append(delta * 1000.0)
		_script_us.append(view.process_usec)
		_max_drawn = maxi(_max_drawn, view.drawn_count)
		_max_labels = maxi(_max_labels, view.label_count)
	if _t >= WARMUP_S + BASE_S + duration:
		_finish()


func _feed() -> void:
	_feed_timer += 1.0 / FEED_HZ
	if _feed_timer <= 0.0:
		_feed_timer = 1.0 / FEED_HZ
	_sim_t += 1.0 / FEED_HZ
	link.frame_received.emit(synthetic_frame(count, _sim_t))


## A slow circle 450 m out and 160 m up, looking at the middle of the swarm
## (unless the chase camera follows a drone: --swarm-follow=ID).
func _orbit_camera() -> void:
	if not view.following_text().is_empty():
		return
	var g := streamer.get_height_at(Vector3.ZERO)
	if is_nan(g):
		g = 0.0
	var a := _t * TAU / 90.0
	var pos := Vector3(450.0 * sin(a), g + 160.0, 450.0 * cos(a))
	camera.global_position = pos
	camera.look_at(Vector3(0.0, g + 50.0, 0.0), Vector3.UP)


## Summary of frame times (ms): average fps, mean, 99th percentile, worst.
static func frame_stats(ms: Array[float]) -> Dictionary:
	if ms.is_empty():
		return {"frames": 0, "avg_fps": 0.0, "mean_ms": 0.0, "p99_ms": 0.0, "max_ms": 0.0}
	var sorted := ms.duplicate()
	sorted.sort()
	var total := 0.0
	for x in ms:
		total += x
	var mean := total / ms.size()
	return {"frames": ms.size(), "avg_fps": snappedf(1000.0 / maxf(mean, 0.001), 0.1), "mean_ms": snappedf(mean, 0.01),
			"p99_ms": snappedf(sorted[mini(int(ms.size() * 0.99), ms.size() - 1)], 0.01),
			"max_ms": snappedf(sorted[-1], 0.01)}


func _finish() -> void:
	_phase = "done"
	var script_total := 0
	var script_max := 0
	for u in _script_us:
		script_total += u
		script_max = maxi(script_max, u)
	var headless := DisplayServer.get_name() == "headless"
	var base := frame_stats(_base_ms)
	var with := frame_stats(_swarm_ms)
	var ratio := float(with["avg_fps"]) / maxf(float(base["avg_fps"]), 0.001)
	var out := {
		"drones": count,
		"drawn": _max_drawn,
		"labels_shown": _max_labels,
		"model": view.model_source(),
		"drone_span_m": view.drone_span,
		"renderer": RenderingServer.get_current_rendering_driver_name(),
		"gpu": RenderingServer.get_video_adapter_name(),
		"headless": headless,
		"without_drones": base,
		"with_drones": with,
		"fps_ratio": snappedf(ratio, 0.001),
		"swarm_script_ms_avg": snappedf(script_total / 1000.0 / maxi(_script_us.size(), 1), 0.001),
		"swarm_script_ms_max": snappedf(script_max / 1000.0, 0.001),
		"terrain_visible_tiles": streamer.stats["visible"],
	}
	var f := FileAccess.open(report_path, FileAccess.WRITE)
	if f != null:
		f.store_string(JSON.stringify(out, "  "))
		f.close()
	print("[swarm-bench] " + JSON.stringify(out))
	var ok := _max_drawn == count and (headless or ratio >= 0.9)
	print("[swarm-bench] RESULT " + ("PASS" if ok else "FAIL"))
	get_tree().quit(0 if ok else 1)
