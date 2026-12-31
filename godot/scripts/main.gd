extends Node3D
## Wires the streamer, camera and HUD together, and runs the optional
## benchmark flight or screenshot:
##   godot --headless --path . -- --benchmark [--duration=60] [--report=/path/report.json]
##   godot --path . -- --screenshot=/tmp/shot.png [--camera=x,y,z] [--look=x,y,z]
##   godot --path . -- --swarm[=ws://127.0.0.1:8765]       (swarm-utm twin on the terrain)
##   godot --headless --path . -- --swarm --swarm-test=20   (connect, exercise, report, quit)
##   --swarm-seek=T starts a replay at sim time T; --swarm-follow=ID chases a drone;
##   --swarm-gis=hot,exposure,los,corridor,rings switches GIS layers on at start
##   godot --path . -- --swarm-bench=200 [--duration=30] [--report=path.json]   (frame rate with a made-up swarm)
##   godot --path . -- --splat=res://splats/demo_tree.ply@34.0550,-117.1810   (Gaussian splat on the ground)
##   godot --path . -- --world=../data/worlds/redlands_downtown   (a world's buildings without a feed)
##   godot --path . --write-movie run.avi -- --swarm [--record-from=S] [--record-to=S] [--record-speed=X] [--record-hud]
##     (records a replay to a video with Movie Maker, then quits; swarm_recorder.gd)

@onready var streamer: TerrainStreamer = $TerrainStreamer
@onready var camera: FlyCamera = $FlyCamera
@onready var hud: CanvasLayer = $HUD
@onready var sun: DirectionalLight3D = $Sun

var config: TerrainConfig

# Benchmark state.
var _bench := false
var _bench_t := 0.0
var _bench_duration := 60.0
var _bench_report_path := "user://benchmark_report.json"
var _bench_next_log := 0.0
var _bench_log: Array[Dictionary] = []
var _bench_first_tile_s := -1.0
var _bench_frame_ms_max := 0.0
var _bench_frames := 0
var _bench_path: Array[Vector3] = []

# swarm-utm link (optional).
var swarm_link: SwarmLink
var swarm_view: SwarmView
var swarm_layers: SwarmLayers
var swarm_timeline: SwarmTimeline
var swarm_recorder: SwarmRecorder
var _place_camera_on_ground := false
var _camera_from_args := false
var _swarm_extent := 500.0
var _swarm_test_s := 0.0
var _swarm_test_t := 0.0
var _swarm_test_step := 0
var _swarm_test_log := {}
var _swarm_seek := -1.0
var _swarm_follow := -1
## GIS layers to switch on at start, e.g. "hot,exposure,los,corridor,rings" or "traffic_s".
var _swarm_gis := ""
## --swarm-bench=N: drones in the made-up swarm (0 = off).
var _swarm_bench_n := 0
## World shown by the last hello, so a feed for the same world keeps the camera.
var _hello_world := ""
# Recording a replay with Movie Maker (--write-movie): --record-* options.
var _record_from := NAN
var _record_to := NAN
var _record_speed := 1.0
var _record_hud := false

# Gaussian splats on the terrain (terrain_config.cfg [splats], --splat=).
var splats: Array[GeoSplat] = []

# Screenshot state.
var _shot_path := ""
var _shot_t := 0.0
var _shot_quiet := 0.0


func _ready() -> void:
	var args := OS.get_cmdline_user_args()
	config = TerrainConfig.load_from("res://terrain_config.cfg")
	config.apply_cmdline(args)
	_setup_sun()
	_apply_quality()

	streamer.setup(config, camera)
	camera.streamer = streamer
	hud.streamer = streamer
	hud.camera = camera
	hud.config = config

	# Start south of the center, looking north over the target.
	camera.look_from(Vector3(0.0, config.start_altitude_m, config.start_offset_south_m), Vector3(0.0, 400.0, 0.0))

	for arg in args:
		if arg == "--benchmark":
			_bench = true
		elif arg.begins_with("--duration="):
			_bench_duration = maxf(arg.get_slice("=", 1).to_float(), 5.0)
		elif arg.begins_with("--report="):
			_bench_report_path = arg.get_slice("=", 1)
		elif arg.begins_with("--screenshot="):
			_shot_path = arg.get_slice("=", 1)
		elif arg.begins_with("--swarm-follow="):
			_swarm_follow = arg.get_slice("=", 1).to_int()
		elif arg.begins_with("--swarm-seek="):
			_swarm_seek = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--swarm-gis="):
			_swarm_gis = arg.get_slice("=", 1)
		elif arg.begins_with("--record-from="):
			_record_from = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--record-to="):
			_record_to = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--record-speed="):
			_record_speed = clampf(arg.get_slice("=", 1).to_float(), 0.05, 64.0)
		elif arg == "--record-hud":
			_record_hud = true
		elif arg.begins_with("--swarm-bench="):
			_swarm_bench_n = maxi(arg.get_slice("=", 1).to_int(), 1)
		elif arg.begins_with("--swarm-test="):
			_swarm_test_s = maxf(arg.get_slice("=", 1).to_float(), 5.0)
		elif arg.begins_with("--camera="):
			_camera_from_args = true
			camera.global_position = _parse_vec3(arg.get_slice("=", 1), camera.global_position)
			camera.look_from(camera.global_position, Vector3(0.0, 400.0, 0.0))
		elif arg.begins_with("--look="):
			_camera_from_args = true
			camera.look_from(camera.global_position, _parse_vec3(arg.get_slice("=", 1), Vector3.ZERO))
	for spec: Dictionary in config.splats:
		var gs := GeoSplat.new()
		gs.name = "GeoSplat_%d" % splats.size()
		gs.spec = spec
		gs.streamer = streamer
		add_child(gs)
		splats.append(gs)
	hud.splats = splats
	if _bench:
		_start_benchmark()
	if _swarm_bench_n > 0:
		config.swarm_enabled = false # the bench feeds the view itself
		_bench = false
	if config.swarm_enabled or not config.world_file().is_empty() or _swarm_bench_n > 0:
		_start_swarm()
	if _swarm_bench_n > 0:
		var sb := SwarmBench.new()
		sb.name = "SwarmBench"
		sb.count = _swarm_bench_n
		for arg in args:
			if arg.begins_with("--duration="):
				sb.duration = maxf(arg.get_slice("=", 1).to_float(), 3.0)
			elif arg.begins_with("--report="):
				sb.report_path = arg.get_slice("=", 1)
		add_child(sb)
		sb.setup(swarm_link, swarm_view, camera, streamer)
	print("Godot Terrain Starter: %s (%.5f, %.5f), zoom %d-%d, offline=%s, imagery=%s" % [config.location_name,
			config.center_lat, config.center_lon, config.root_zoom, config.deepest_zoom(), config.offline,
			not config.imagery_url.is_empty()])
	print("Quality: preset %s, lod_factor %.2f, MSAA %s, shadows %s (%d cascade%s, %.0f m), collision %.0f m, %d tiles kept" % [
			"none" if config.preset.is_empty() else config.preset, config.lod_factor,
			"off" if config.msaa == 0 else "%dx" % config.msaa, "on" if config.shadows else "off",
			config.shadow_splits, "" if config.shadow_splits == 1 else "s", config.shadow_distance_m,
			config.collision_radius_m if config.collision_enabled else 0.0, config.max_loaded_tiles])


func _start_swarm() -> void:
	swarm_link = SwarmLink.new()
	swarm_link.name = "SwarmLink"
	add_child(swarm_link)
	swarm_view = SwarmView.new()
	swarm_view.name = "SwarmView"
	swarm_view.model_path = config.drone_model
	swarm_view.max_labels = config.drone_labels_max
	add_child(swarm_view)
	swarm_view.setup(swarm_link, streamer, camera, config.drone_span_m)
	print("Drones: %s, %.2f m across, up to %d labels" % [swarm_view.model_source(), config.drone_span_m,
			config.drone_labels_max])
	swarm_layers = SwarmLayers.new()
	swarm_layers.name = "SwarmLayers"
	add_child(swarm_layers)
	swarm_layers.setup(swarm_view, swarm_link)
	for part in _swarm_gis.split(",", false):
		match part:
			"exposure": swarm_layers.show_exposure = true
			"los": swarm_layers.show_los = true
			"corridor": swarm_layers.show_corridor = true
			"rings": swarm_layers.show_rings = true
			"now": swarm_layers.los_up_to_now = true
			_:
				var i := SwarmLayers.METRICS.find(part)
				if i > 0:
					swarm_layers.metric_index = i
	swarm_link.hello_received.connect(_on_swarm_hello)
	hud.swarm = swarm_view
	hud.swarm_link = swarm_link
	hud.swarm_layers = swarm_layers
	if _swarm_follow >= 0:
		swarm_view.follow(_swarm_follow)
	var wf := config.world_file()
	if not wf.is_empty():
		if swarm_link.load_world(wf):
			print("World: %s, %d buildings, shown until a feed connects" % [wf, swarm_layers.building_count()])
		else:
			print("World: no %s yet (make it with fetch_osm.py and scripts/osm_to_world.py, docs/godot.md)" % wf)
	swarm_timeline = SwarmTimeline.new()
	swarm_timeline.name = "SwarmTimeline"
	swarm_timeline.setup(swarm_link, swarm_view)
	hud.add_child(swarm_timeline)
	if config.swarm_enabled and not SwarmRecorder.movie_path().is_empty():
		swarm_recorder = SwarmRecorder.new()
		swarm_recorder.name = "SwarmRecorder"
		swarm_recorder.from_t = _record_from
		swarm_recorder.to_t = _record_to
		swarm_recorder.speed = _record_speed
		swarm_recorder.keep_hud = _record_hud
		add_child(swarm_recorder)
		swarm_recorder.setup(swarm_link, swarm_view, streamer, swarm_timeline, hud)
	if config.swarm_enabled:
		swarm_link.start(config.swarm_url)
		print("Swarm: connecting to %s" % config.swarm_url)


## Sun from Gazebo's world.sdf (direction -0.4 0.25 -0.9 in x east, y north,
## z up: high in the south-east), with shadows so buildings stand out.
func _setup_sun() -> void:
	var dir := Vector3(-0.4, -0.9, -0.25).normalized() # Godot: x east, y up, -z north
	sun.look_at_from_position(Vector3.ZERO, dir, Vector3.UP)
	sun.light_energy = 1.05 # The sun is higher than before (63 deg): keep the ground as bright.
	sun.shadow_enabled = config.shadows
	sun.directional_shadow_max_distance = config.shadow_distance_m
	sun.directional_shadow_mode = config.shadow_mode() as DirectionalLight3D.ShadowMode
	sun.shadow_blur = 1.0


## Anti-aliasing and the splat backend from the config (or its preset). The
## GDGS setting must be set before the first splat picks a backend.
func _apply_quality() -> void:
	get_viewport().msaa_3d = config.msaa_mode() as Viewport.MSAA
	if not config.splat_backend.is_empty():
		ProjectSettings.set_setting("gdgs/rendering/backend", config.splat_backend)


## Moves the terrain to the twin's world origin and frames the world.
func _on_swarm_hello(msg: Dictionary) -> void:
	var o: Dictionary = msg.get("origin", {})
	var lat := float(o.get("lat", config.center_lat))
	var lon := float(o.get("lon", config.center_lon))
	config.location_name = "swarm-utm: %s" % str(msg.get("world", "?"))
	if absf(lat - streamer.frame.center_lat) > 1e-9 or absf(lon - streamer.frame.center_lon) > 1e-9:
		streamer.recenter(lat, lon)
	var b: Array = msg.get("bounds_m", [-500, -500, 500, 500])
	_swarm_extent = 300.0
	for v: Variant in b:
		_swarm_extent = maxf(_swarm_extent, absf(float(v)))
	var world := str(msg.get("world", "?"))
	# A feed for the world already on screen (from its world folder) keeps the camera where it is.
	_place_camera_on_ground = not _camera_from_args and world != _hello_world
	_hello_world = world
	if _swarm_seek >= 0.0:
		swarm_link.send_command("seek", {"t": _swarm_seek})
	print("Swarm: world %s at %.6f, %.6f (%s), %d hubs, %d no-fly volumes" % [msg.get("world", "?"), lat, lon,
			msg.get("mode", "?"), (msg.get("hubs", []) as Array).size(), (msg.get("no_fly", []) as Array).size()])


## Once the ground under the origin is known, look at the world from the south.
func _place_swarm_camera() -> void:
	var g := streamer.get_height_at(Vector3.ZERO)
	if is_nan(g):
		return
	_place_camera_on_ground = false
	var h := g + _swarm_extent * 0.8
	camera.look_from(Vector3(0.0, h, _swarm_extent * 1.6), Vector3(0.0, g, 0.0))


## Headless check of the swarm link: connect, change speed, seek, report.
func _process_swarm_test(delta: float) -> void:
	_swarm_test_t += delta
	var replay := swarm_view.mode == "replay"
	if _swarm_test_step == 0 and _swarm_test_t > 3.0 and swarm_link.is_open():
		_swarm_test_step = 1
		_swarm_test_log["t_before_seek"] = swarm_view.sim_t
		if replay:
			swarm_link.send_command("speed", {"speed": 4.0})
			var span: Array = swarm_link.hello.get("span", [0.0, 0.0])
			var mid := (float(span[0]) + float(span[1])) * 0.5
			_swarm_test_log["seek_to"] = mid
			swarm_link.send_command("seek", {"t": mid})
	# Then the timeline: jump to the next event after mid-run, if the run has one.
	if _swarm_test_step == 1 and _swarm_test_t > 6.0 and replay:
		_swarm_test_step = 2
		_swarm_test_log["event_list"] = swarm_link.has_event_list
		_swarm_test_log["run_events"] = swarm_link.run_events.size()
		_swarm_test_log["run_los"] = swarm_link.run_los.size()
		var span := SwarmTimeline.span_of(swarm_link.hello)
		var j := SwarmTimeline.jump_target(SwarmTimeline.times_of(swarm_link.run_events), swarm_view.sim_t, true,
				span[0], span[1])
		if not is_nan(j[0]):
			_swarm_test_log["jump_to"] = j[0]
			swarm_timeline.jump(swarm_link.run_events, "t", true, false)
	if _swarm_test_t < _swarm_test_s:
		return
	var sample := {}
	for id in [0, 1, 2, 3]:
		var p: Variant = swarm_view.drone_position(id)
		if p != null:
			var gp: Vector3 = p
			sample[str(id)] = {"godot": [snappedf(gp.x, 0.1), snappedf(gp.y, 0.1), snappedf(gp.z, 0.1)],
					"ground": snappedf(swarm_view.ground_at(gp.x, gp.z), 0.1)}
	var out := {
		"url": config.swarm_url,
		"connected": swarm_link.is_open(),
		"world": swarm_view.world_name,
		"mode": swarm_view.mode,
		"origin": [swarm_view.origin_lat, swarm_view.origin_lon],
		"terrain_center": [streamer.frame.center_lat, streamer.frame.center_lon],
		"messages": swarm_link.stats,
		"drones": swarm_view.drone_count(),
		"nonconforming": swarm_view.nonconforming_count(),
		"intent_boxes": swarm_view.box_count(),
		"buildings": swarm_layers.building_count(),
		"gis_sets": swarm_link.layers.size(),
		"drones_with_predictions": swarm_view.predicted_count,
		"sim_t": swarm_view.sim_t,
		"speed": swarm_view.speed,
		"events": swarm_view.recent_events,
		"terrain_visible_tiles": streamer.stats["visible"],
		"origin_ground_m": streamer.get_height_at(Vector3.ZERO),
		"sample_positions": sample,
	}
	out.merge(_swarm_test_log)
	print("[swarm-test] " + JSON.stringify(out))
	var ok := bool(out["connected"]) and int(swarm_link.stats["frames"]) > 0 and int(out["drones"]) > 0 \
			and absf(streamer.frame.center_lat - swarm_view.origin_lat) < 1e-9
	if replay:
		ok = ok and is_equal_approx(swarm_view.speed, 4.0) and swarm_view.sim_t >= float(_swarm_test_log.get("seek_to", 0.0)) - 1.0
		ok = ok and bool(_swarm_test_log.get("event_list", false)) \
				and swarm_view.sim_t >= float(_swarm_test_log.get("jump_to", 0.0)) - 1.0
	print("[swarm-test] RESULT " + ("PASS" if ok else "FAIL"))
	_swarm_test_s = 0.0
	get_tree().quit(0 if ok else 1)


func _parse_vec3(text: String, fallback: Vector3) -> Vector3:
	var p := text.split(",")
	if p.size() != 3:
		return fallback
	return Vector3(p[0].to_float(), p[1].to_float(), p[2].to_float())


## Waits until nothing is loading (or 90 s), then saves the frame and quits.
func _process_screenshot(delta: float) -> void:
	_shot_t += delta
	var busy := streamer.fetcher.queued_count() + streamer.fetcher.inflight_count() + int(streamer.stats["building"])
	_shot_quiet = _shot_quiet + delta if busy == 0 and _shot_t > 2.0 else 0.0
	if _shot_quiet < 1.5 and _shot_t < 90.0:
		return
	var img := get_viewport().get_texture().get_image()
	var err := img.save_png(_shot_path)
	print("Screenshot saved to %s (error %d) after %.1f s, %d tiles visible" % [_shot_path, err, _shot_t,
			streamer.stats["visible"]])
	_shot_path = ""
	get_tree().quit(0 if err == OK else 1)


func _start_benchmark() -> void:
	camera.autopilot = true
	Engine.max_fps = 60
	streamer.tile_ready.connect(func(_k: int) -> void:
		if _bench_first_tile_s < 0.0:
			_bench_first_tile_s = _bench_t)
	# Flight: high overview, descend over downtown, fly east toward Mentone and
	# the foothills, then climb out. Heights are above ground where terrain is
	# loaded (see _process).
	_bench_path = [
		Vector3(0, 6000, 6000),
		Vector3(0, 6000, 6000),
		Vector3(0, 400, 1200),
		Vector3(0, 250, 0),
		Vector3(6000, 300, -1500),
		Vector3(12000, 600, -3000),
		Vector3(4000, 4000, 4000),
	]
	print("Benchmark: %.0f s flight, report -> %s" % [_bench_duration, _bench_report_path])


func _process(delta: float) -> void:
	if _place_camera_on_ground:
		_place_swarm_camera()
	if _swarm_test_s > 0.0 and swarm_view != null:
		_process_swarm_test(delta)
	if not _shot_path.is_empty():
		_process_screenshot(delta)
	if not _bench:
		return
	_bench_t += delta
	_bench_frames += 1
	if _bench_t > 1.0:
		_bench_frame_ms_max = maxf(_bench_frame_ms_max, delta * 1000.0)

	# Position along the path (piecewise linear), heights as clearance above ground.
	var u := clampf(_bench_t / _bench_duration, 0.0, 1.0) * (_bench_path.size() - 1)
	var i := mini(int(u), _bench_path.size() - 2)
	var p := _bench_path[i].lerp(_bench_path[i + 1], u - i)
	var ground := streamer.get_height_at(p)
	var target_y := p.y + (ground if not is_nan(ground) else 400.0)
	var pos := Vector3(p.x, target_y, p.z)
	var ahead := _bench_path[mini(i + 2, _bench_path.size() - 1)]
	camera.global_position = pos
	var look := Vector3(ahead.x, target_y - 200.0, ahead.z - 1.0)
	if pos.distance_to(look) > 1.0:
		camera.look_at(look, Vector3.UP)

	if _bench_t >= _bench_next_log:
		_bench_next_log += 1.0
		_log_sample()
	if _bench_t >= _bench_duration:
		_finish_benchmark()


func _log_sample() -> void:
	var s := streamer.stats
	var f := streamer.fetcher.stats
	var built: int = s["meshes_built"]
	var sample := {
		"t": snappedf(_bench_t, 0.01),
		"cam": [roundf(camera.global_position.x), roundf(camera.global_position.y), roundf(camera.global_position.z)],
		"agl": snappedf(camera.height_above_ground(), 0.1) if not is_nan(camera.height_above_ground()) else null,
		"visible": s["visible"],
		"visible_by_zoom": s["visible_by_zoom"].duplicate(),
		"loaded": s["ready"],
		"building": s["building"],
		"waiting": s["requested"],
		"failed": s["failed"],
		"queued": streamer.fetcher.queued_count(),
		"inflight": streamer.fetcher.inflight_count(),
		"downloaded": f["responses_ok"],
		"cache_hits": f["cache_hits"],
		"net_failures": f["failures"],
		"mb": snappedf(f["bytes_downloaded"] / 1048576.0, 0.01),
		"meshes_built": built,
		"build_ms_avg": snappedf(s["build_ms_total"] / maxi(built, 1), 0.01),
		"evicted": s["evicted"],
		"visible_detail": s["visible_detail"],
		"colliders": s["colliders"],
	}
	_bench_log.append(sample)
	print("[bench] t=%5.1fs cam=%s agl=%s visible=%d %s detail=%d colliders=%d loaded=%d building=%d waiting=%d queued=%d inflight=%d dl=%d cache=%d fail=%d MB=%.2f mesh_ms_avg=%.1f" % [
		sample["t"], str(sample["cam"]), str(sample["agl"]), sample["visible"], str(sample["visible_by_zoom"]),
		sample["visible_detail"], sample["colliders"],
		sample["loaded"], sample["building"], sample["waiting"], sample["queued"], sample["inflight"],
		sample["downloaded"], sample["cache_hits"], sample["net_failures"], sample["mb"], sample["build_ms_avg"]])


func _finish_benchmark() -> void:
	_bench = false
	var s := streamer.stats
	var f := streamer.fetcher.stats
	var built: int = s["meshes_built"]
	var summary := {
		"location": config.location_name,
		"center": [config.center_lat, config.center_lon],
		"duration_s": snappedf(_bench_t, 0.01),
		"frames": _bench_frames,
		"avg_fps": snappedf(_bench_frames / maxf(_bench_t, 0.001), 0.1),
		"max_frame_ms_after_1s": snappedf(_bench_frame_ms_max, 0.1),
		"first_tile_ready_s": snappedf(_bench_first_tile_s, 0.01),
		"meshes_built": built,
		"build_ms_avg": snappedf(s["build_ms_total"] / maxi(built, 1), 0.01),
		"build_ms_max": snappedf(s["build_ms_max"], 0.01),
		"tiles_downloaded": f["responses_ok"],
		"cache_hits": f["cache_hits"],
		"network_failures": f["failures"],
		"megabytes_downloaded": snappedf(f["bytes_downloaded"] / 1048576.0, 0.01),
		"imagery_applied": s["imagery_applied"],
		"imagery_failed": s["imagery_failed"],
		"evicted": s["evicted"],
		"detail_local_reads": f["local_reads"],
		"detail_missing": s["detail_missing"],
		"max_visible_detail": _bench_log.reduce(func(m: int, x: Dictionary) -> int: return maxi(m, x["visible_detail"]), 0),
		"max_colliders": _bench_log.reduce(func(m: int, x: Dictionary) -> int: return maxi(m, x["colliders"]), 0),
		"max_visible": _bench_log.reduce(func(m: int, x: Dictionary) -> int: return maxi(m, x["visible"]), 0),
		"offline": config.offline,
		"samples": _bench_log,
	}
	var f_out := FileAccess.open(_bench_report_path, FileAccess.WRITE)
	if f_out != null:
		f_out.store_string(JSON.stringify(summary, "  "))
		f_out.close()
	var short := summary.duplicate()
	short.erase("samples")
	print("[bench] SUMMARY " + JSON.stringify(short))
	var ok: bool = built > 0 and int(summary["max_visible"]) > 0
	print("[bench] RESULT " + ("PASS" if ok else "FAIL"))
	get_tree().quit(0 if ok else 1)
