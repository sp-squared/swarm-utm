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
## Keys: P play/pause, R restart, comma/period seek -/+30 s, [ / ] speed,
## F follow the next drone (Esc stops), B intent boxes, T trails, L labels,
## N predictions (the twin's +10 / 30 / 60 s positions, when the run has them).
## The timeline (swarm_timeline.gd) adds click to seek and X / Z / M jumps.

const COLOR_OK := Color(0.2, 0.85, 0.35)
const COLOR_BAD := Color(0.95, 0.2, 0.2)
const COLOR_CERT := Color(0.25, 0.5, 1.0, 0.18)
const COLOR_UNCERT := Color(1.0, 0.55, 0.1, 0.22)
const TRAIL_POINTS := 90
const TRAIL_STEP_S := 0.5

var link: SwarmLink
var streamer: TerrainStreamer
var camera: FlyCamera
## Rotor-tip to rotor-tip width (m). 6 m is easy to see from far; 0.75 m is a real x500.
var drone_span := 6.0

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
var _trail_mesh: ImmediateMesh
var _trail_node: MeshInstance3D
var _pred_mesh: ImmediateMesh
var _pred_node: MeshInstance3D
var _trail_timer := 0.0
var _origin_ground := NAN
var _follow_index := -1
var _follow_wanted := -1
var _static_dirty := true
var _static_timer := 0.0
var _last_boxes: Array = []
var _mat_ok: StandardMaterial3D
var _mat_bad: StandardMaterial3D
var _mat_rotor: StandardMaterial3D
var _mat_nose: StandardMaterial3D


class Drone:
	var id: int
	var node: Node3D
	var body: Array[MeshInstance3D] = []
	var label: Label3D
	var sim_pos := Vector3.ZERO ## Sim frame (x east, y north, z up).
	var target := Vector3.ZERO ## Godot frame.
	var yaw := 0.0
	var lean := Vector3.UP ## Godot frame.
	var ok := true
	var trail := PackedVector3Array()
	var seen_t := 0.0
	var pred := PackedVector3Array() ## Predicted Godot positions, nearest horizon first.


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
	_make_materials()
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
	_trail_mesh = ImmediateMesh.new()
	_trail_node = MeshInstance3D.new()
	_trail_node.name = "Trails"
	_trail_node.mesh = _trail_mesh
	var trail_mat := StandardMaterial3D.new()
	trail_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	trail_mat.vertex_color_use_as_albedo = true
	_trail_node.material_override = trail_mat
	add_child(_trail_node)
	_pred_mesh = ImmediateMesh.new()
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
		var lean: Variant = v.get("lean")
		if lean is Array and (lean as Array).size() == 3:
			var l: Array = lean
			d.lean = Vector3(float(l[0]), float(l[2]), -float(l[1])).normalized()
		else:
			d.lean = Vector3.UP
		var ok := bool(v.get("ok", true))
		if ok != d.ok or fresh:
			d.ok = ok
			for mi in d.body:
				mi.material_override = _mat_ok if ok else _mat_bad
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
		# Drones waiting on their pads would stack their labels on the hub's.
		d.label.visible = show_labels and d.sim_pos.z > 3.0
	_trail_timer -= delta
	if _trail_timer <= 0.0:
		_trail_timer = TRAIL_STEP_S
		_update_trails()
	_update_predictions()
	_update_follow()


func _update_trails() -> void:
	_trail_mesh.clear_surfaces()
	_trail_node.visible = show_trails
	if not show_trails:
		return
	var any := false
	for id: int in _drones:
		var d: Drone = _drones[id]
		if not d.node.visible:
			continue
		d.trail.append(d.node.position)
		if d.trail.size() > TRAIL_POINTS:
			d.trail = d.trail.slice(d.trail.size() - TRAIL_POINTS)
		if d.trail.size() < 2:
			continue
		if not any:
			_trail_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
			any = true
		var col := COLOR_OK if d.ok else COLOR_BAD
		for i in range(1, d.trail.size()):
			var a := float(i) / d.trail.size()
			_trail_mesh.surface_set_color(Color(col, a))
			_trail_mesh.surface_add_vertex(d.trail[i - 1])
			_trail_mesh.surface_set_color(Color(col, a))
			_trail_mesh.surface_add_vertex(d.trail[i])
	if any:
		_trail_mesh.surface_end()


## A line from each drone through its predicted positions, with a small
## cross at each horizon, fading with time ahead.
func _update_predictions() -> void:
	_pred_mesh.clear_surfaces()
	_pred_node.visible = show_predictions
	if not show_predictions:
		return
	var any := false
	var col := Color(0.4, 0.9, 1.0)
	for id: int in _drones:
		var d: Drone = _drones[id]
		if d.pred.is_empty() or not d.node.visible:
			continue
		if not any:
			_pred_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
			any = true
		var prev := d.node.position
		for i in d.pred.size():
			var a := 1.0 - 0.25 * i
			var p := d.pred[i]
			_pred_mesh.surface_set_color(Color(col, a))
			_pred_mesh.surface_add_vertex(prev)
			_pred_mesh.surface_set_color(Color(col, a))
			_pred_mesh.surface_add_vertex(p)
			var s := 2.0 + drone_span * 0.3
			for axis: Vector3 in [Vector3.RIGHT, Vector3.UP, Vector3.BACK]:
				_pred_mesh.surface_set_color(Color(col, a))
				_pred_mesh.surface_add_vertex(p - axis * s)
				_pred_mesh.surface_set_color(Color(col, a))
				_pred_mesh.surface_add_vertex(p + axis * s)
			prev = p
	if any:
		_pred_mesh.surface_end()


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

func _make_materials() -> void:
	_mat_ok = StandardMaterial3D.new()
	_mat_ok.albedo_color = COLOR_OK
	_mat_ok.roughness = 0.6
	_mat_bad = StandardMaterial3D.new()
	_mat_bad.albedo_color = COLOR_BAD
	_mat_bad.roughness = 0.6
	_mat_bad.emission_enabled = true
	_mat_bad.emission = COLOR_BAD * 0.4
	_mat_rotor = StandardMaterial3D.new()
	_mat_rotor.albedo_color = Color(0.1, 0.1, 0.1, 0.35)
	_mat_rotor.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_mat_nose = StandardMaterial3D.new()
	_mat_nose.albedo_color = Color(1.0, 0.55, 0.0)


## A small quadrotor with its nose along +X, sized by drone_span.
func _make_drone(id: int) -> Drone:
	var d := Drone.new()
	d.id = id
	var root := Node3D.new()
	root.name = "Drone_%d" % id
	var s := drone_span / 0.75 # Model is built at x500 scale (0.75 m span).
	var body := MeshInstance3D.new()
	var bm := BoxMesh.new()
	bm.size = Vector3(0.3, 0.12, 0.22) * s
	body.mesh = bm
	root.add_child(body)
	d.body.append(body)
	var arm_len := 0.53 * s
	for angle in [PI / 4.0, -PI / 4.0]:
		var arm := MeshInstance3D.new()
		var am := BoxMesh.new()
		am.size = Vector3(arm_len, 0.045 * s, 0.045 * s)
		arm.mesh = am
		arm.rotation.y = angle
		root.add_child(arm)
		d.body.append(arm)
	for i in 4:
		var a := PI / 4.0 + i * PI / 2.0
		var hub_pos := Vector3(cos(a), 0.0, sin(a)) * arm_len * 0.5
		var rotor := MeshInstance3D.new()
		var cm := CylinderMesh.new()
		cm.top_radius = 0.12 * s
		cm.bottom_radius = 0.12 * s
		cm.height = 0.005 * s
		rotor.mesh = cm
		rotor.material_override = _mat_rotor
		rotor.position = hub_pos + Vector3(0.0, 0.05 * s, 0.0)
		root.add_child(rotor)
	var nose := MeshInstance3D.new()
	var nm := BoxMesh.new()
	nm.size = Vector3(0.06, 0.05, 0.06) * s
	nose.mesh = nm
	nose.material_override = _mat_nose
	nose.position = Vector3(0.13 * s, 0.0, 0.0)
	root.add_child(nose)
	var label := Label3D.new()
	label.text = str(id)
	label.billboard = BaseMaterial3D.BILLBOARD_ENABLED
	label.fixed_size = true
	label.pixel_size = 0.0015
	label.font_size = 24
	label.outline_size = 6
	label.no_depth_test = true
	label.position = Vector3(0.0, 0.25 * s + 1.0, 0.0)
	root.add_child(label)
	d.label = label
	d.node = root
	for mi in d.body:
		mi.material_override = _mat_ok
	add_child(root)
	_drones[id] = d
	return d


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
