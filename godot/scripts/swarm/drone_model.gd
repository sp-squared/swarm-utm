class_name DroneModel
extends RefCounted
## The quadrotor drawn for every drone: a Holybro x500 V2 at its real size
## (500 mm motor to motor, 10 inch props, 0.75 m from prop tip to prop tip
## across the diagonal), Y up, nose along +X, skids on y = 0.
##
## The model ships as res://models/x500.glb (written from build_x500() by
## tools/export_x500.gd), and any glTF can stand in for it ([swarm]
## drone_model): nodes named rotor* or prop* (and everything under them) spin
## about their own origin on the model's up axis. A name ending in _cw or _ccw
## sets the direction; otherwise it follows the X layout (front right and rear
## left turn counter-clockwise seen from above, as on PX4's x500). Surfaces
## whose material is named body* take the drone's status colour; with none,
## every fixed surface does.
##
## merge() turns the node tree into one ArrayMesh, so a MultiMesh draws the
## whole swarm in a few draw calls (one per surface). Spinning surfaces carry
## their hub and direction in CUSTOM0, and SPIN_SHADER turns them by the
## instance's phase (INSTANCE_CUSTOM.r, radians).

const WHEELBASE_M := 0.5
const PROP_RADIUS_M := 0.127
const ROTOR_Y := 0.235
## Prop tip to prop tip across the diagonal.
const SPAN_M := WHEELBASE_M + 2.0 * PROP_RADIUS_M
const DEFAULT_PATH := "res://models/x500.glb"

const SPIN_SHADER := """
shader_type spatial;
render_mode cull_disabled%s;
uniform vec4 albedo : source_color = vec4(1.0);
uniform sampler2D albedo_texture : source_color, hint_default_white;
uniform float roughness = 0.8;
void vertex() {
	// CUSTOM0: hub (model frame) and direction (+1 counter-clockwise seen from above).
	float a = INSTANCE_CUSTOM.r * CUSTOM0.w;
	float c = cos(a);
	float s = sin(a);
	vec3 p = VERTEX - CUSTOM0.xyz;
	VERTEX = CUSTOM0.xyz + vec3(c * p.x + s * p.z, p.y, -s * p.x + c * p.z);
	NORMAL = vec3(c * NORMAL.x + s * NORMAL.z, NORMAL.y, -s * NORMAL.x + c * NORMAL.z);
}
void fragment() {
	vec4 col = texture(albedo_texture, UV) * albedo;
	ALBEDO = col.rgb;
	ROUGHNESS = roughness;
	%s
}
"""

static var _shaders := {}


## The model at path (a .glb or .gltf, res:// or a file path), merged for a
## MultiMesh. Falls back to the built-in x500 when it can't be read.
## Returns {mesh: ArrayMesh, span: float, rotors: int, source: String}.
static func load_model(path: String = DEFAULT_PATH) -> Dictionary:
	var root := load_scene(path)
	var source := path
	if root == null:
		if not path.is_empty():
			push_warning("DroneModel: could not read %s, drawing the built-in x500" % path)
		root = build_x500()
		source = "built-in x500"
	var out := merge(root)
	root.free()
	if int(out["rotors"]) == 0:
		push_warning("DroneModel: %s has no node named rotor* or prop*, so nothing spins" % source)
	out["source"] = source
	return out


## The glTF's node tree, or null.
static func load_scene(path: String) -> Node3D:
	if path.is_empty():
		return null
	var node: Node = null
	if path.begins_with("res://") and ResourceLoader.exists(path):
		var scene: Variant = load(path)
		if scene is PackedScene:
			node = (scene as PackedScene).instantiate()
	if node == null and FileAccess.file_exists(path):
		var doc := GLTFDocument.new()
		var state := GLTFState.new()
		if doc.append_from_file(path, state) == OK:
			node = doc.generate_scene(state)
	if node is Node3D:
		return node
	if node != null:
		node.free()
	return null


## Merges every mesh under root into one ArrayMesh in root's frame, one
## surface per material (all four props share theirs).
## {mesh, span (prop tip to tip, from the vertices), rotors (spinning parts)}.
static func merge(root: Node3D) -> Dictionary:
	var parts: Array = []
	_collect(root, root, Transform3D.IDENTITY, parts)
	var tint_all := true
	for part: Dictionary in parts:
		if not part["spin"] and _is_body(part["material"]):
			tint_all = false
	var groups := {} # [material id, spin] -> {material, spin, v, n, uv, c, custom}
	var order: Array = []
	var rotors := {}
	var reach := 0.0
	for part: Dictionary in parts:
		var src: Material = part["material"]
		var key := "%d/%s" % [0 if src == null else src.get_instance_id(), part["spin"]]
		if not groups.has(key):
			groups[key] = {"material": src, "spin": part["spin"], "v": PackedVector3Array(),
					"n": PackedVector3Array(), "uv": PackedVector2Array(), "c": PackedColorArray(),
					"custom": PackedFloat32Array()}
			order.append(key)
		var g: Dictionary = groups[key]
		var arrays: Array = part["arrays"]
		var xf: Transform3D = part["xform"]
		var nb := xf.basis.inverse().transposed()
		var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
		var normals: Variant = arrays[Mesh.ARRAY_NORMAL]
		var uvs: Variant = arrays[Mesh.ARRAY_TEX_UV]
		var cols: Variant = arrays[Mesh.ARRAY_COLOR]
		var idx: Variant = arrays[Mesh.ARRAY_INDEX]
		var count: int = (idx as PackedInt32Array).size() if idx is PackedInt32Array else verts.size()
		var hub: Vector3 = part.get("hub", Vector3.ZERO)
		var dir: float = part.get("dir", 1.0)
		if part["spin"]:
			rotors[part["rotor"]] = true
		# Packed arrays are values in GDScript: fill locals, then store them back.
		var gv: PackedVector3Array = g["v"]
		var gn: PackedVector3Array = g["n"]
		var guv: PackedVector2Array = g["uv"]
		var gc: PackedColorArray = g["c"]
		var gcu: PackedFloat32Array = g["custom"]
		for k in count:
			var i: int = (idx as PackedInt32Array)[k] if idx is PackedInt32Array else k
			var p := xf * verts[i]
			reach = maxf(reach, Vector2(p.x, p.z).length())
			gv.append(p)
			gn.append((nb * (normals as PackedVector3Array)[i]).normalized() if normals is PackedVector3Array else Vector3.UP)
			guv.append((uvs as PackedVector2Array)[i] if uvs is PackedVector2Array else Vector2.ZERO)
			gc.append((cols as PackedColorArray)[i] if cols is PackedColorArray else Color.WHITE)
			if part["spin"]:
				gcu.append_array(PackedFloat32Array([hub.x, hub.y, hub.z, dir]))
		g["v"] = gv
		g["n"] = gn
		g["uv"] = guv
		g["c"] = gc
		g["custom"] = gcu
	var mesh := ArrayMesh.new()
	for key: String in order:
		var g: Dictionary = groups[key]
		var arrays := []
		arrays.resize(Mesh.ARRAY_MAX)
		arrays[Mesh.ARRAY_VERTEX] = g["v"]
		arrays[Mesh.ARRAY_NORMAL] = g["n"]
		arrays[Mesh.ARRAY_TEX_UV] = g["uv"]
		arrays[Mesh.ARRAY_COLOR] = g["c"]
		var flags := 0
		var material: Material
		if g["spin"]:
			arrays[Mesh.ARRAY_CUSTOM0] = g["custom"]
			flags = Mesh.ARRAY_CUSTOM_RGBA_FLOAT << Mesh.ARRAY_FORMAT_CUSTOM0_SHIFT
			material = spin_material(g["material"])
		else:
			material = fixed_material(g["material"], tint_all or _is_body(g["material"]))
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays, [], {}, flags)
		mesh.surface_set_material(mesh.get_surface_count() - 1, material)
	return {"mesh": mesh, "span": reach * 2.0, "rotors": rotors.size()}


static func _collect(node: Node, root: Node3D, xf: Transform3D, parts: Array) -> void:
	var here := xf
	if node != root and node is Node3D:
		here = xf * (node as Node3D).transform
	if node is MeshInstance3D and (node as MeshInstance3D).mesh != null:
		var mi := node as MeshInstance3D
		var rotor := _rotor_of(mi, root)
		for s in mi.mesh.get_surface_count():
			# Points and lines aren't drawn; primitive meshes (BoxMesh...) are always triangles.
			if mi.mesh is ArrayMesh and (mi.mesh as ArrayMesh).surface_get_primitive_type(s) != Mesh.PRIMITIVE_TRIANGLES:
				continue
			var part := {"arrays": mi.mesh.surface_get_arrays(s), "xform": here,
					"material": mi.get_active_material(s), "spin": rotor != null}
			if rotor != null:
				var hub := _root_transform(rotor, root).origin
				part["hub"] = hub
				part["rotor"] = rotor.get_instance_id()
				part["dir"] = spin_direction(rotor.name, hub)
			parts.append(part)
	for c in node.get_children():
		_collect(c, root, here, parts)


## The nearest node at or above n named rotor* or prop*, or null.
static func _rotor_of(n: Node, root: Node3D) -> Node3D:
	var cur := n
	while cur != null and cur != root:
		var lower := str(cur.name).to_lower()
		if cur is Node3D and (lower.begins_with("rotor") or lower.begins_with("prop")):
			return cur as Node3D
		cur = cur.get_parent()
	return null


static func _root_transform(n: Node3D, root: Node3D) -> Transform3D:
	var xf := Transform3D.IDENTITY
	var cur: Node = n
	while cur != null and cur != root:
		if cur is Node3D:
			xf = (cur as Node3D).transform * xf
		cur = cur.get_parent()
	return xf


## +1 counter-clockwise seen from above, -1 clockwise. A name ending in _cw or
## _ccw decides; otherwise the X layout with the nose on +X and right on +Z:
## front right (+x, +z) and rear left counter-clockwise.
static func spin_direction(node_name: String, hub: Vector3) -> float:
	var lower := node_name.to_lower()
	if lower.ends_with("_ccw"):
		return 1.0
	if lower.ends_with("_cw"):
		return -1.0
	return 1.0 if hub.x * hub.z >= 0.0 else -1.0


static func _is_body(m: Material) -> bool:
	return m != null and m.resource_name.to_lower().begins_with("body")


## A fixed part's material. Tinted ones take the drone's status colour from the
## MultiMesh instance colour (white albedo, so the colour shows as sent).
static func fixed_material(src: Material, tinted: bool) -> Material:
	var m: StandardMaterial3D
	if src is StandardMaterial3D:
		m = (src as StandardMaterial3D).duplicate()
	else:
		m = StandardMaterial3D.new()
		m.roughness = 0.6
	if tinted:
		m.vertex_color_use_as_albedo = true
		m.albedo_color = Color.WHITE
	return m


## A spinning part's material: SPIN_SHADER with the source's colour, texture,
## roughness and transparency.
static func spin_material(src: Material) -> ShaderMaterial:
	var color := Color(0.1, 0.1, 0.1)
	var tex: Texture2D = null
	var rough := 0.8
	var alpha := false
	if src is BaseMaterial3D:
		var b := src as BaseMaterial3D
		color = b.albedo_color
		tex = b.albedo_texture
		rough = b.roughness
		alpha = b.transparency != BaseMaterial3D.TRANSPARENCY_DISABLED or color.a < 0.999
	var sm := ShaderMaterial.new()
	sm.shader = spin_shader(alpha)
	sm.set_shader_parameter("albedo", color)
	sm.set_shader_parameter("roughness", rough)
	if tex != null:
		sm.set_shader_parameter("albedo_texture", tex)
	sm.resource_name = "spin_" + (src.resource_name if src != null else "rotor")
	return sm


static func spin_shader(alpha: bool) -> Shader:
	if not _shaders.has(alpha):
		var sh := Shader.new()
		sh.code = SPIN_SHADER % [", blend_mix, depth_draw_opaque" if alpha else "", "ALPHA = col.a;" if alpha else ""]
		_shaders[alpha] = sh
	return _shaders[alpha]


# ---------------------------------------------------------------- built-in x500

## The x500 as a node tree: "airframe" (body, frame, nose surfaces) and four
## "rotor_N" nodes at the motor tops, each holding its prop disc and blades.
static func build_x500() -> Node3D:
	var root := Node3D.new()
	root.name = "x500"
	var mats := {
		"body": _mat("body", Color(0.85, 0.85, 0.85), 0.5),
		"frame": _mat("frame", Color(0.13, 0.13, 0.15), 0.6),
		"nose": _mat("nose", Color(1.0, 0.55, 0.0), 0.5),
		"disc": _mat("rotor_disc", Color(0.1, 0.1, 0.1, 0.3), 1.0),
		"blade": _mat("blade", Color(0.05, 0.05, 0.05), 0.7),
	}
	(mats["disc"] as StandardMaterial3D).transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	var air := ArrayMesh.new()
	var body := _begin(mats["body"])
	_box(body, Vector3(0.0, 0.19, 0.0), Vector3(0.16, 0.035, 0.16)) # centre plates
	body.commit(air)
	var frame := _begin(mats["frame"])
	_box(frame, Vector3(0.0, 0.225, 0.0), Vector3(0.13, 0.035, 0.07)) # battery
	_box(frame, Vector3(-0.03, 0.155, 0.0), Vector3(0.1, 0.03, 0.08)) # flight controller and payload bay
	var half := WHEELBASE_M * 0.5
	for k in 4:
		var a := PI / 4.0 + k * PI / 2.0
		var dirv := Vector3(cos(a), 0.0, sin(a))
		_box(frame, dirv * (0.05 + (half - 0.05) * 0.5) + Vector3(0.0, 0.19, 0.0), Vector3(half - 0.05, 0.018, 0.018), -a)
		_cylinder(frame, dirv * half + Vector3(0.0, 0.215, 0.0), 0.014, 0.03) # motor
	for sz: float in [-1.0, 1.0]:
		_box(frame, Vector3(0.0, 0.006, sz * 0.11), Vector3(0.3, 0.012, 0.012)) # skid
		for sx: float in [-1.0, 1.0]:
			_box(frame, Vector3(sx * 0.08, 0.085, sz * 0.11), Vector3(0.012, 0.17, 0.012)) # leg
	_cylinder(frame, Vector3(-0.05, 0.27, 0.0), 0.004, 0.06) # GPS mast
	_cylinder(frame, Vector3(-0.05, 0.305, 0.0), 0.028, 0.012) # GPS puck
	frame.commit(air)
	var nose := _begin(mats["nose"])
	_box(nose, Vector3(0.09, 0.19, 0.0), Vector3(0.03, 0.025, 0.05))
	nose.commit(air)
	var airframe := MeshInstance3D.new()
	airframe.name = "airframe"
	airframe.mesh = air
	root.add_child(airframe)
	var prop_mesh := ArrayMesh.new()
	var disc := _begin(mats["disc"])
	_cylinder(disc, Vector3.ZERO, PROP_RADIUS_M, 0.002, 28)
	disc.commit(prop_mesh)
	var blade := _begin(mats["blade"])
	_box(blade, Vector3(0.0, 0.002, 0.0), Vector3(PROP_RADIUS_M * 2.0, 0.004, 0.022), PI / 6.0)
	blade.commit(prop_mesh)
	for k in 4:
		var a := PI / 4.0 + k * PI / 2.0
		var rotor := Node3D.new()
		rotor.name = "rotor_%d" % k
		rotor.position = Vector3(cos(a), 0.0, sin(a)) * half + Vector3(0.0, ROTOR_Y, 0.0)
		var prop := MeshInstance3D.new()
		prop.name = "prop"
		prop.mesh = prop_mesh
		rotor.add_child(prop)
		root.add_child(rotor)
	return root


static func _mat(mat_name: String, color: Color, rough: float) -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.resource_name = mat_name
	m.albedo_color = color
	m.roughness = rough
	m.cull_mode = BaseMaterial3D.CULL_DISABLED
	return m


static func _begin(m: Material) -> SurfaceTool:
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	st.set_material(m)
	return st


## A box centred at c, turned by yaw about +Y.
static func _box(st: SurfaceTool, c: Vector3, size: Vector3, yaw: float = 0.0) -> void:
	var b := Basis(Vector3.UP, yaw)
	var h := size * 0.5
	var faces := [[Vector3.RIGHT, Vector3.UP, Vector3.BACK], [Vector3.LEFT, Vector3.UP, Vector3.FORWARD],
			[Vector3.UP, Vector3.BACK, Vector3.RIGHT], [Vector3.DOWN, Vector3.BACK, Vector3.LEFT],
			[Vector3.BACK, Vector3.UP, Vector3.LEFT], [Vector3.FORWARD, Vector3.UP, Vector3.RIGHT]]
	for f: Array in faces:
		var n: Vector3 = f[0]
		var u: Vector3 = f[1]
		var v: Vector3 = f[2]
		var q: Array[Vector3] = []
		for ab: Vector2 in [Vector2(-1, -1), Vector2(1, -1), Vector2(1, 1), Vector2(-1, 1)]:
			q.append(c + b * ((n + u * ab.x + v * ab.y) * h))
		st.set_normal(b * n)
		for i: int in [0, 1, 2, 0, 2, 3]:
			st.add_vertex(q[i])


static func _cylinder(st: SurfaceTool, c: Vector3, r: float, h: float, seg: int = 16) -> void:
	for side: float in [1.0, -1.0]:
		var y := c.y + h * 0.5 * side
		st.set_normal(Vector3(0.0, side, 0.0))
		for i in seg:
			var a0 := TAU * i / seg
			var a1 := TAU * (i + 1) / seg
			var p0 := Vector3(c.x + r * cos(a0), y, c.z + r * sin(a0))
			var p1 := Vector3(c.x + r * cos(a1), y, c.z + r * sin(a1))
			st.add_vertex(Vector3(c.x, y, c.z))
			st.add_vertex(p1 if side > 0.0 else p0)
			st.add_vertex(p0 if side > 0.0 else p1)
	for i in seg:
		var a0 := TAU * i / seg
		var a1 := TAU * (i + 1) / seg
		var n0 := Vector3(cos(a0), 0.0, sin(a0))
		var n1 := Vector3(cos(a1), 0.0, sin(a1))
		var t0 := c + n0 * r + Vector3(0.0, h * 0.5, 0.0)
		var b0 := c + n0 * r - Vector3(0.0, h * 0.5, 0.0)
		var t1 := c + n1 * r + Vector3(0.0, h * 0.5, 0.0)
		var b1 := c + n1 * r - Vector3(0.0, h * 0.5, 0.0)
		for pn: Array in [[t0, n0], [t1, n1], [b1, n1], [t0, n0], [b1, n1], [b0, n0]]:
			st.set_normal(pn[1])
			st.add_vertex(pn[0])
