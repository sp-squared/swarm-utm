class_name SwarmView
extends Node3D
## Draws the swarm-utm twin in Godot: drones, trails, hubs and pads, no-fly
## volumes, the world bounds and the intent boxes in force.
##
## Frames: the sim uses x east, y north, z up in meters, with z measured above
## the ground at the world origin (a flat world). Godot uses +X east, +Y up,
## -Z north. Like the CesiumJS page, each drone is drawn at the terrain height
## under it plus its z, so its height above ground is kept on slopes.
##
## Drones are one MultiMesh of DroneModel (the x500, or [swarm] drone_model),
## so hundreds cost a few draw calls; each drone keeps a light node for its
## label and the chase camera. Rotors spin while a drone flies and stop once it
## has sat still on a pad (or the ground) for a few seconds. Tilt comes from
## the frame's lean (PX4's thrust direction) when it has one, else from the
## change in velocity, as on the CesiumJS page.
##
## Keys: P play/pause, R restart, comma/period seek -/+30 s, [ / ] speed,
## F follow the next drone (Esc stops), B intent boxes, T trails, L labels,
## N predictions (the twin's +10 / 30 / 60 s positions, when the run has them).
## The timeline (swarm_timeline.gd) adds click to seek and X / Z / M jumps.

const COLOR_OK := Color(0.2, 0.85, 0.35)
const COLOR_BAD := Color(0.95, 0.2, 0.2)
## Model tint while not conforming: brighter than COLOR_BAD, standing in for the
## emission the old per-drone material had.
const COLOR_BAD_MODEL := Color(1.3, 0.22, 0.2)
const COLOR_CERT := Color(0.25, 0.5, 1.0, 0.18)
const COLOR_UNCERT := Color(1.0, 0.55, 0.1, 0.22)
const TRAIL_POINTS := 90
const TRAIL_STEP_S := 0.5
const G := 9.81
## Tilt limit, as on the CesiumJS page.
const MAX_TILT := deg_to_rad(60.0)
## Drawn rotor speed (rad/s) and how fast rotors spin up or down (rad/s per s).
## Real props turn about 100 times faster, which a 60 Hz frame can't show.
const SPIN_RATE := 60.0
const SPIN_ACCEL := 45.0
## A drone counts as parked after this long below PARK_SPEED near a pad's height.
const PARK_AFTER_S := 3.0
const PARK_SPEED := 0.15
## Floats per MultiMesh instance: a 3x4 transform, a colour, custom data.
const STRIDE := 20

var link: SwarmLink
var streamer: TerrainStreamer
var camera: FlyCamera
## Rotor-tip to rotor-tip width (m). 6 m is easy to see from far; 0.75 m is a real x500.
var drone_span := 6.0
## glTF drawn for each drone (see DroneModel); "" for the built-in x500.
var model_path := DroneModel.DEFAULT_PATH
## Labels shown at most, nearest the camera first (0 = none).
var max_labels := 60

var world_name := ""
var origin_lat := 0.0
var origin_lon := 0.0
var bounds := PackedFloat64Array()
var sim_t := 0.0
var playing := true
var speed := 1.0
var mode := ""
var recent_events: Array[String] = []
var show_boxes := true
var show_trails := true
var show_labels := true
var show_predictions := true
## Drones with a prediction in the newest frame.
var predicted_count := 0

var _drones := {} ## id -> Drone
var _hub_root: Node3D
var _boxes: MultiMeshInstance3D
var _fleet: MultiMeshInstance3D
var _fleet_buf := PackedFloat32Array()
## Drones drawn in the newest frame (the MultiMesh's visible instances).
var drawn_count := 0
## Labels shown after the newest label pass.
var label_count := 0
## Microseconds the last _process took (for --swarm-bench).
var process_usec := 0
var _model_scale := 1.0
var _model_source := ""
var _pad_heights := PackedFloat64Array()
var _trail_mesh: ArrayMesh
var _trail_node: MeshInstance3D
var _trail_mat: ShaderMaterial
var _trail_clock := 0.0
var _pred_mesh: ArrayMesh
var _pred_node: MeshInstance3D
var _pred_timer := 0.0
var _label_timer := 0.0
var _trail_timer := 0.0
var _origin_ground := NAN
var _follow_index := -1
var _follow_wanted := -1
var _static_dirty := true
var _static_timer := 0.0
var _last_boxes: Array = []


class Drone:
	var id: int
	var node: Node3D ## Holds the label; the MultiMesh draws the model at its transform.
	var label: Label3D
	var sim_pos := Vector3.ZERO ## Sim frame (x east, y north, z up).
	var target := Vector3.ZERO ## Godot frame.
	var yaw := 0.0
	var lean := Vector3.UP ## Godot frame.
	var ok := true
	var trail := PackedVector3Array() ## Line pairs, oldest first.
	var trail_t := PackedVector2Array() ## Per vertex: (time on the trail clock, 0).
	var trail_last := Vector3.INF
	var seen_t := 0.0
	var pred := PackedVector3Array() ## Predicted Godot positions, nearest horizon first.
	var vel := Vector3.ZERO ## Sim frame.
	var vel_t := NAN ## Sim time of vel.
	var acc := Vector3.ZERO ## Filtered acceleration (sim frame).
	var still_s := 0.0 ## Sim seconds spent slow near a pad's height.
	var spin_rate := 0.0
	var spin_phase := 0.0


func setup(p_link: SwarmLink, p_streamer: TerrainStreamer, p_camera: FlyCamera, p_span: float) -> void:
	link = p_link
	streamer = p_streamer
	camera = p_camera
	drone_span = p_span
	link.hello_received.connect(_on_hello)
	link.frame_received.connect(_on_frame)
	link.boxes_received.connect(_on_boxes)
	link.clock_received.connect(_on_clock)
	streamer.tile_ready.connect(func(_k: int) -> void: _static_dirty = true)
	_make_fleet()
	_hub_root = Node3D.new()
	_hub_root.name = "Hubs"
	add_child(_hub_root)
	_boxes = MultiMeshInstance3D.new()
	_boxes.name = "IntentBoxes"
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	mm.mesh = BoxMesh.new()
	_boxes.multimesh = mm
	var box_mat := StandardMaterial3D.new()
	box_mat.vertex_color_use_as_albedo = true
	box_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	box_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	box_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	_boxes.material_override = box_mat
	_boxes.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_boxes)
	_trail_mesh = ArrayMesh.new()
	_trail_node = MeshInstance3D.new()
	_trail_node.name = "Trails"
	_trail_node.mesh = _trail_mesh
	_trail_mat = ShaderMaterial.new()
	_trail_mat.shader = trail_shader()
	_trail_mat.set_shader_parameter("span", TRAIL_POINTS * TRAIL_STEP_S)
	_trail_node.material_override = _trail_mat
	_trail_node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_trail_node)
	_pred_mesh = ArrayMesh.new()
	_pred_node = MeshInstance3D.new()
	_pred_node.name = "Predictions"
	_pred_node.mesh = _pred_mesh
	var pred_mat := StandardMaterial3D.new()
	pred_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	pred_mat.vertex_color_use_as_albedo = true
	pred_mat.no_depth_test = true
	_pred_node.material_override = pred_mat
	add_child(_pred_node)


# ---------------------------------------------------------------- frames

## Sim position (x east, y north, z above ground) to a Godot position on the terrain.
func sim_to_local(x: float, y: float, z: float) -> Vector3:
	return Vector3(x, ground_at(x, -y) + z, -y)


## Terrain height at a Godot (x, z), falling back to the ground at the origin
## (or 0) until the terrain there has loaded.
func ground_at(gx: float, gz: float) -> float:
	var h := NAN
	if streamer != null and streamer.frame != null:
		h = streamer.get_height_at(Vector3(gx, 0.0, gz))
		if is_nan(_origin_ground):
			_origin_ground = streamer.get_height_at(Vector3.ZERO)
	if not is_nan(h):
		return h
	return 0.0 if is_nan(_origin_ground) else _origin_ground


func drone_count() -> int:
	return _drones.size()


func nonconforming_count() -> int:
	var n := 0
	for id: int in _drones:
		if not (_drones[id] as Drone).ok:
			n += 1
	return n


func box_count() -> int:
	return _boxes.multimesh.instance_count


## Godot position of a drone (for tests and the camera), or null.
func drone_position(id: int) -> Variant:
	var d: Drone = _drones.get(id)
	return null if d == null else d.node.global_position


func _on_hello(msg: Dictionary) -> void:
	world_name = str(msg.get("world", ""))
	mode = str(msg.get("mode", ""))
	var o: Dictionary = msg.get("origin", {})
	origin_lat = float(o.get("lat", 0.0))
	origin_lon = float(o.get("lon", 0.0))
	bounds = PackedFloat64Array(msg.get("bounds_m", [0, 0, 0, 0]))
	_pad_heights = PackedFloat64Array([0.0])
	for hub: Dictionary in msg.get("hubs", []):
		_pad_heights.append(float(hub.get("z", 0.0)))
	_origin_ground = NAN
	for id: int in _drones:
		(_drones[id] as Drone).node.queue_free()
	_drones.clear()
	_static_dirty = true
	if mode == "world":
		_push_event("Showing %s from its world folder (no feed yet)" % world_name)
	else:
		_push_event("Connected to %s (%s)" % [world_name, mode])


func _on_clock(msg: Dictionary) -> void:
	playing = bool(msg.get("playing", true))
	speed = float(msg.get("speed", 1.0))


func _on_frame(msg: Dictionary) -> void:
	sim_t = float(msg.get("t", sim_t))
	var seen := {}
	for v: Dictionary in msg.get("veh", []):
		var id := int(v.get("id", -1))
		var p: Array = v.get("p", [0, 0, 0])
		if p.size() < 3:
			continue
		var d: Drone = _drones.get(id)
		var fresh := d == null
		if fresh:
			d = _make_drone(id)
		d.sim_pos = Vector3(float(p[0]), float(p[1]), float(p[2]))
		d.target = sim_to_local(d.sim_pos.x, d.sim_pos.y, d.sim_pos.z)
		if fresh:
			d.node.position = d.target
		var yaw: Variant = v.get("yaw")
		if yaw != null:
			d.yaw = float(yaw)
		var vel := _vec3(v.get("v"))
		if vel != Vector3.INF:
			update_motion(d, vel, sim_t, _near_pad_height(d.sim_pos.z))
		var lean_sim := _vec3(v.get("lean"))
		if lean_sim == Vector3.INF and vel != Vector3.INF:
			lean_sim = d.acc + Vector3(0.0, 0.0, G) # Tier A: what the change in velocity implies.
		d.lean = lean_from_sim(lean_sim)
		d.ok = bool(v.get("ok", true))
		d.seen_t = sim_t
		seen[id] = true
	# Drones missing from the frame have landed and left the log, or not started.
	for id: int in _drones.keys():
		if not seen.has(id):
			(_drones[id] as Drone).node.visible = false
		else:
			(_drones[id] as Drone).node.visible = true
	_read_predictions(msg)
	for e: Dictionary in msg.get("ev", []):
		add_event(e)


## [x, y, z] as a Vector3, or Vector3.INF when missing.
static func _vec3(a: Variant) -> Vector3:
	if a is Array and (a as Array).size() == 3:
		return Vector3(float(a[0]), float(a[1]), float(a[2]))
	return Vector3.INF


## Sim-frame thrust direction (lean, or acceleration plus gravity) to a Godot
## up vector, tilted at most MAX_TILT. Vector3.INF or zero means level.
static func lean_from_sim(l: Vector3) -> Vector3:
	if l == Vector3.INF or l.length() < 1e-6:
		return Vector3.UP
	var up := Vector3(l.x, l.z, -l.y).normalized()
	var tilt := up.angle_to(Vector3.UP)
	if tilt > MAX_TILT:
		up = Vector3.UP.slerp(up, MAX_TILT / tilt).normalized()
	return up


## Filters the acceleration from successive velocities (as the CesiumJS page
## does) and counts how long the drone has sat still near a pad. A jump back in
## time (seek, restart) or a long gap starts over.
static func update_motion(d: Drone, vel: Vector3, t: float, near_pad: bool) -> void:
	if not is_nan(d.vel_t) and t > d.vel_t and t - d.vel_t < 2.0:
		var dt := t - d.vel_t
		var k := minf(1.0, dt / 0.8)
		d.acc += k * ((vel - d.vel) / dt - d.acc)
		d.still_s = d.still_s + dt if near_pad and vel.length() < PARK_SPEED else 0.0
	else:
		d.acc = Vector3.ZERO
		d.still_s = PARK_AFTER_S if near_pad and vel.length() < PARK_SPEED else 0.0
	d.vel = vel
	d.vel_t = t


func _near_pad_height(z: float) -> bool:
	for h in _pad_heights:
		if absf(z - h) < 1.5:
			return true
	return _pad_heights.is_empty() and absf(z) < 1.5


## Adds a run event ({t, kind, text, warn}) to the on-screen log.
func add_event(e: Dictionary) -> void:
	_push_event("t=%.0f s  %s%s" % [float(e.get("t", 0.0)), "! " if bool(e.get("warn", false)) else "",
			str(e.get("text", e.get("kind", "")))])


## frame.pred = {"10": {"<vid>": [x, y, z]}, "30": {...}, "60": {...}} (sim frame).
func _read_predictions(msg: Dictionary) -> void:
	var pred: Variant = msg.get("pred")
	if not (pred is Dictionary):
		return # Predictions come every few seconds; keep the last ones until then.
	var horizons: Array = (pred as Dictionary).keys()
	horizons.sort_custom(func(a: Variant, b: Variant) -> bool: return float(a) < float(b))
	predicted_count = 0
	for id: int in _drones:
		var d: Drone = _drones[id]
		d.pred = PackedVector3Array()
		for h: Variant in horizons:
			var per: Dictionary = pred[h]
			var p: Variant = per.get(str(id))
			if p is Array and (p as Array).size() == 3:
				d.pred.append(sim_to_local(float(p[0]), float(p[1]), float(p[2])))
		if not d.pred.is_empty():
			predicted_count += 1


func _on_boxes(msg: Dictionary) -> void:
	_last_boxes = msg.get("b", [])
	_rebuild_boxes()


func _rebuild_boxes() -> void:
	var mm := _boxes.multimesh
	mm.instance_count = _last_boxes.size()
	for i in _last_boxes.size():
		var b: Dictionary = _last_boxes[i]
		var lo: Array = b.get("lo", [0, 0, 0])
		var size: Array = b.get("size", [1, 1, 1])
		var sx := float(size[0])
		var sy := float(size[1])
		var sz := float(size[2])
		var cx := float(lo[0]) + sx * 0.5
		var cy := float(lo[1]) + sy * 0.5
		var c := sim_to_local(cx, cy, float(lo[2]) + sz * 0.5)
		var basis := Basis.from_scale(Vector3(maxf(sx, 0.1), maxf(sz, 0.1), maxf(sy, 0.1)))
		mm.set_instance_transform(i, Transform3D(basis, c))
		mm.set_instance_color(i, COLOR_CERT if bool(b.get("cert", false)) else COLOR_UNCERT)
	_boxes.visible = show_boxes


func _push_event(text: String) -> void:
	recent_events.append(text)
	while recent_events.size() > 6:
		recent_events.pop_front()


# ---------------------------------------------------------------- per frame

func _process(delta: float) -> void:
	if link == null:
		return
	var t0 := Time.get_ticks_usec()
	# Rebuild ground-dependent pieces as terrain arrives, at most once a second.
	_static_timer -= delta
	if _static_dirty and _static_timer <= 0.0 and not link.hello.is_empty():
		_static_dirty = false
		_static_timer = 1.0
		_build_static(link.hello)
		_rebuild_boxes()
		for id: int in _drones:
			var d: Drone = _drones[id]
			d.target = sim_to_local(d.sim_pos.x, d.sim_pos.y, d.sim_pos.z)
	var k := 1.0 - exp(-12.0 * delta)
	for id: int in _drones:
		var d: Drone = _drones[id]
		d.node.position = d.node.position.lerp(d.target, k)
		var q_yaw := Quaternion(Vector3.UP, d.yaw)
		var q_tilt := Quaternion(Vector3.UP, d.lean) if d.lean.angle_to(Vector3.UP) > 0.001 else Quaternion.IDENTITY
		d.node.quaternion = d.node.quaternion.slerp(q_tilt * q_yaw, k)
		var want := 0.0 if d.still_s >= PARK_AFTER_S else SPIN_RATE
		d.spin_rate = move_toward(d.spin_rate, want, SPIN_ACCEL * delta)
		d.spin_phase = fmod(d.spin_phase + d.spin_rate * delta, TAU)
	_update_fleet()
	_label_timer -= delta
	if _label_timer <= 0.0:
		_label_timer = 0.5
		_update_labels()
	_trail_clock += delta
	_trail_mat.set_shader_parameter("now", _trail_clock)
	_trail_timer -= delta
	if _trail_timer <= 0.0:
		_trail_timer = TRAIL_STEP_S
		_update_trails()
	_pred_timer -= delta
	if _pred_timer <= 0.0:
		_pred_timer = 0.1
		_update_predictions()
	_update_follow()
	process_usec = Time.get_ticks_usec() - t0


## Writes every shown drone into the MultiMesh buffer: transform (model scaled
## to drone_span), status colour, rotor phase.
func _update_fleet() -> void:
	var mm := _fleet.multimesh
	var n := 0
	for id: int in _drones:
		if (_drones[id] as Drone).node.visible:
			n += 1
	if n > mm.instance_count:
		mm.visible_instance_count = -1
		mm.instance_count = maxi(n, maxi(64, mm.instance_count * 2))
		_fleet_buf.resize(mm.instance_count * STRIDE)
		_fleet_buf.fill(0.0)
	var i := 0
	for id: int in _drones:
		var d: Drone = _drones[id]
		if not d.node.visible:
			continue
		pack_instance(_fleet_buf, i, Transform3D(Basis(d.node.quaternion).scaled(Vector3.ONE * _model_scale), d.node.position),
				COLOR_OK if d.ok else COLOR_BAD_MODEL, d.spin_phase)
		i += 1
	mm.buffer = _fleet_buf
	mm.visible_instance_count = n
	drawn_count = n


## One MultiMesh instance in buf (layout checked against set_instance_* on a
## real renderer): basis rows with the origin as the 4th column, then the
## colour, then custom data (r = rotor phase).
static func pack_instance(buf: PackedFloat32Array, i: int, xf: Transform3D, color: Color, phase: float) -> void:
	var o := i * STRIDE
	var b := xf.basis
	buf[o] = b.x.x
	buf[o + 1] = b.y.x
	buf[o + 2] = b.z.x
	buf[o + 3] = xf.origin.x
	buf[o + 4] = b.x.y
	buf[o + 5] = b.y.y
	buf[o + 6] = b.z.y
	buf[o + 7] = xf.origin.y
	buf[o + 8] = b.x.z
	buf[o + 9] = b.y.z
	buf[o + 10] = b.z.z
	buf[o + 11] = xf.origin.z
	buf[o + 12] = color.r
	buf[o + 13] = color.g
	buf[o + 14] = color.b
	buf[o + 15] = color.a
	buf[o + 16] = phase
	buf[o + 17] = 0.0
	buf[o + 18] = 0.0
	buf[o + 19] = 0.0


## Labels for the max_labels flying drones nearest the camera. Drones waiting
## on their pads would stack their labels on the hub's.
func _update_labels() -> void:
	var cam := camera.global_position if camera != null and camera.is_inside_tree() else Vector3.ZERO
	var near: Array = []
	for id: int in _drones:
		var d: Drone = _drones[id]
		d.label.visible = false
		if show_labels and d.node.visible and d.sim_pos.z > 3.0:
			near.append([d.node.position.distance_squared_to(cam), d])
	if near.size() > max_labels:
		near.sort_custom(func(a: Array, b: Array) -> bool: return a[0] < b[0])
		near.resize(max_labels)
	for e: Array in near:
		(e[1] as Drone).label.visible = true
	label_count = near.size()


## Each drone's trail is kept as line pairs with the time each point was laid;
## the shader fades them by age, so a rebuild only joins the arrays.
func _update_trails() -> void:
	_trail_node.visible = show_trails
	var verts := PackedVector3Array()
	var times := PackedVector2Array()
	var cols := PackedColorArray()
	for id: int in _drones:
		var d: Drone = _drones[id]
		if not d.node.visible:
			continue
		var p := d.node.position
		if d.trail_last != Vector3.INF:
			d.trail.append(d.trail_last)
			d.trail.append(p)
			d.trail_t.append(Vector2(_trail_clock - TRAIL_STEP_S, 0.0))
			d.trail_t.append(Vector2(_trail_clock, 0.0))
			var keep := (TRAIL_POINTS - 1) * 2
			if d.trail.size() > keep:
				d.trail = d.trail.slice(d.trail.size() - keep)
				d.trail_t = d.trail_t.slice(d.trail_t.size() - keep)
		d.trail_last = p
		if not show_trails or d.trail.is_empty():
			continue
		verts.append_array(d.trail)
		times.append_array(d.trail_t)
		var c := PackedColorArray()
		c.resize(d.trail.size())
		c.fill(COLOR_OK if d.ok else COLOR_BAD)
		cols.append_array(c)
	_trail_mesh.clear_surfaces()
	if verts.is_empty():
		return
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_TEX_UV] = times
	arrays[Mesh.ARRAY_COLOR] = cols
	_trail_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_LINES, arrays)


## A line from each drone through its predicted positions, with a small
## cross at each horizon, fading with time ahead. Rebuilt 10 times a second.
func _update_predictions() -> void:
	_pred_node.visible = show_predictions
	_pred_mesh.clear_surfaces()
	if not show_predictions:
		return
	var verts := PackedVector3Array()
	var cols := PackedColorArray()
	var col := Color(0.4, 0.9, 1.0)
	var s := 2.0 + drone_span * 0.3
	for id: int in _drones:
		var d: Drone = _drones[id]
		if d.pred.is_empty() or not d.node.visible:
			continue
		var prev := d.node.position
		for i in d.pred.size():
			var c := Color(col, 1.0 - 0.25 * i)
			var p := d.pred[i]
			verts.append_array(PackedVector3Array([prev, p, p - Vector3.RIGHT * s, p + Vector3.RIGHT * s,
					p - Vector3.UP * s, p + Vector3.UP * s, p - Vector3.BACK * s, p + Vector3.BACK * s]))
			for j in 8:
				cols.append(c)
			prev = p
	if verts.is_empty():
		return
	var arrays := []
	arrays.resize(Mesh.ARRAY_MAX)
	arrays[Mesh.ARRAY_VERTEX] = verts
	arrays[Mesh.ARRAY_COLOR] = cols
	_pred_mesh.add_surface_from_arrays(Mesh.PRIMITIVE_LINES, arrays)


func _update_follow() -> void:
	if camera == null:
		return
	var ids := _drones.keys()
	ids.sort()
	if _follow_wanted >= 0 and ids.has(_follow_wanted):
		_follow_index = ids.find(_follow_wanted)
		_follow_wanted = -1
		camera.autopilot = true
	if _follow_index < 0:
		return
	if _follow_index >= ids.size():
		_stop_follow()
		return
	var d: Drone = _drones[ids[_follow_index]]
	var fwd := Vector3(cos(d.yaw), 0.0, -sin(d.yaw))
	var want := d.node.position - fwd * (drone_span * 7.0 + 25.0) + Vector3.UP * (drone_span * 2.5 + 10.0)
	camera.global_position = camera.global_position.lerp(want, 0.1)
	if camera.global_position.distance_to(d.node.position) > 1.0:
		camera.look_at(d.node.position, Vector3.UP)


## Chase camera on one drone (by id) once it appears. -1 stops.
func follow(id: int) -> void:
	_follow_wanted = id


func _stop_follow() -> void:
	_follow_index = -1
	if camera != null:
		camera.autopilot = false
		camera._sync_angles()


func _unhandled_input(event: InputEvent) -> void:
	if link == null or not (event is InputEventKey) or not event.pressed or event.echo:
		return
	match (event as InputEventKey).keycode:
		KEY_P:
			link.send_command("pause" if playing else "play")
		KEY_R:
			link.send_command("restart")
		KEY_COMMA:
			link.send_command("seek", {"t": sim_t - 30.0})
		KEY_PERIOD:
			link.send_command("seek", {"t": sim_t + 30.0})
		KEY_BRACKETLEFT:
			link.send_command("speed", {"speed": speed / 2.0})
		KEY_BRACKETRIGHT:
			link.send_command("speed", {"speed": speed * 2.0})
		KEY_B:
			show_boxes = not show_boxes
			_boxes.visible = show_boxes
		KEY_T:
			show_trails = not show_trails
		KEY_L:
			show_labels = not show_labels
			_label_timer = 0.0
		KEY_N:
			show_predictions = not show_predictions
		KEY_F:
			_follow_index += 1
			if _follow_index >= _drones.size():
				_stop_follow()
			elif camera != null:
				camera.autopilot = true
		KEY_ESCAPE:
			if _follow_index >= 0:
				_stop_follow()


func following_text() -> String:
	if _follow_index < 0:
		return ""
	var ids := _drones.keys()
	ids.sort()
	return "following drone %s" % str(ids[_follow_index]) if _follow_index < ids.size() else ""


# ---------------------------------------------------------------- building

## The MultiMesh that draws every drone. The model's status-coloured parts
## take the instance colour; its rotors turn by the instance's custom data.
func _make_fleet() -> void:
	var model := DroneModel.load_model(model_path)
	_model_source = model["source"]
	_model_scale = drone_span / maxf(float(model["span"]), 0.01)
	_fleet = MultiMeshInstance3D.new()
	_fleet.name = "Drones"
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	mm.use_custom_data = true
	mm.mesh = model["mesh"]
	_fleet.multimesh = mm
	# Like the page: no drone shadows, which would cost a shadow pass per cascade.
	_fleet.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(_fleet)


func model_source() -> String:
	return _model_source


## The drone's label node. The MultiMesh draws the model at its transform.
func _make_drone(id: int) -> Drone:
	var d := Drone.new()
	d.id = id
	var root := Node3D.new()
	root.name = "Drone_%d" % id
	var label := Label3D.new()
	label.text = str(id)
	label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	label.fixed_size = true
	label.pixel_size = 0.0015
	label.font_size = 24
	label.outline_size = 6
	label.no_depth_test = true
	label.visible = false
	label.position = Vector3(0.0, drone_span * 0.45 + 1.0, 0.0)
	root.add_child(label)
	d.label = label
	d.node = root
	add_child(root)
	_drones[id] = d
	return d


## Trails fade by age: UV.x is the time each point was laid on the trail clock.
static func trail_shader() -> Shader:
	var sh := Shader.new()
	sh.code = """
shader_type spatial;
render_mode unshaded, blend_mix, cull_disabled, depth_draw_never;
uniform float now;
uniform float span = 45.0;
void fragment() {
	ALBEDO = COLOR.rgb;
	ALPHA = COLOR.a * clamp(1.0 - (now - UV.x) / span, 0.0, 1.0);
}
"""
	return sh


## Hubs, pads, no-fly volumes and the world bounds. Rebuilt when terrain
## arrives, so they sit on the ground.
func _build_static(h: Dictionary) -> void:
	for c in _hub_root.get_children():
		c.queue_free()
	var pad_mat := StandardMaterial3D.new()
	pad_mat.albedo_color = Color(0.95, 0.95, 0.95)
	var hub_mat := StandardMaterial3D.new()
	hub_mat.albedo_color = Color(0.2, 0.4, 0.9)
	for hub: Dictionary in h.get("hubs", []):
		var hx := float(hub.get("x", 0.0))
		var hy := float(hub.get("y", 0.0))
		var hz := float(hub.get("z", 0.0))
		var lbl := Label3D.new()
		lbl.text = str(hub.get("name", "hub"))
		lbl.billboard = BaseMaterial3D.BILLBOARD_ENABLED
		lbl.fixed_size = true
		lbl.pixel_size = 0.0015
		lbl.font_size = 28
		lbl.outline_size = 8
		lbl.modulate = Color(0.7, 0.85, 1.0)
		lbl.position = sim_to_local(hx, hy, hz + 25.0)
		_hub_root.add_child(lbl)
		for pad: Array in hub.get("pads", []):
			var mi := MeshInstance3D.new()
			var bm := BoxMesh.new()
			bm.size = Vector3(4.0, 0.3, 4.0)
			mi.mesh = bm
			mi.material_override = pad_mat
			mi.position = sim_to_local(float(pad[0]), float(pad[1]), hz + 0.15)
			_hub_root.add_child(mi)
		var mark := MeshInstance3D.new()
		var cyl := CylinderMesh.new()
		cyl.top_radius = 1.0
		cyl.bottom_radius = 1.0
		cyl.height = 20.0
		mark.mesh = cyl
		mark.material_override = hub_mat
		mark.position = sim_to_local(hx, hy, hz + 10.0)
		_hub_root.add_child(mark)
	for nf: Dictionary in h.get("no_fly", []):
		var mi := _no_fly_mesh(nf)
		if mi != null:
			_hub_root.add_child(mi)
	if bounds.size() == 4:
		_hub_root.add_child(_bounds_lines())


func _no_fly_mesh(nf: Dictionary) -> MeshInstance3D:
	var poly := PackedVector2Array()
	for p: Array in nf.get("polygon", []):
		poly.append(Vector2(float(p[0]), float(p[1])))
	if poly.size() < 3:
		return null
	var g0 := ground_at(0.0, 0.0)
	var floor_y := g0 + float(nf.get("floor", 0.0))
	var ceil_y := g0 + float(nf.get("ceiling", 120.0))
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in poly.size():
		var a := poly[i]
		var b := poly[(i + 1) % poly.size()]
		var a0 := Vector3(a.x, floor_y, -a.y)
		var b0 := Vector3(b.x, floor_y, -b.y)
		var a1 := Vector3(a.x, ceil_y, -a.y)
		var b1 := Vector3(b.x, ceil_y, -b.y)
		for v in [a0, b0, b1, a0, b1, a1]:
			st.add_vertex(v)
	var tris := Geometry2D.triangulate_polygon(poly)
	for i in tris.size():
		var p := poly[tris[i]]
		st.add_vertex(Vector3(p.x, ceil_y, -p.y))
	st.generate_normals()
	var mi := MeshInstance3D.new()
	mi.mesh = st.commit()
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(1.0, 0.15, 0.15, 0.18)
	mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mi.material_override = mat
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	mi.name = "NoFly_%s" % str(nf.get("id", ""))
	return mi


func _bounds_lines() -> MeshInstance3D:
	var im := ImmediateMesh.new()
	var x0 := bounds[0]
	var y0 := bounds[1]
	var x1 := bounds[2]
	var y1 := bounds[3]
	var corners := [Vector2(x0, y0), Vector2(x1, y0), Vector2(x1, y1), Vector2(x0, y1)]
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	for i in 4:
		var a: Vector2 = corners[i]
		var b: Vector2 = corners[(i + 1) % 4]
		var steps := 20
		for s in steps:
			var p := a.lerp(b, float(s) / steps)
			var q := a.lerp(b, float(s + 1) / steps)
			im.surface_add_vertex(sim_to_local(p.x, p.y, 1.0))
			im.surface_add_vertex(sim_to_local(q.x, q.y, 1.0))
	im.surface_end()
	var mi := MeshInstance3D.new()
	mi.mesh = im
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = Color(1.0, 1.0, 0.3)
	mi.material_override = mat
	mi.name = "WorldBounds"
	return mi
