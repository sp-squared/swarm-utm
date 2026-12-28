class_name SwarmLayers
extends Node3D
## Buildings and GIS layers for the swarm-utm viewer.
##
## Buildings: the sim's OSM footprints (the server's `buildings` message, or
## the world's airspace.json without a feed), extruded from base to top above
## the terrain at each footprint, in Gazebo's per-building greys, with flat
## faces, so they cast shadows on the ground. Walls reach down to the lowest
## ground under the footprint, so none float on a slope.
## GIS (`layers` messages, from cesium_view.py --gis): 50 m cells coloured by a
## metric or Gi* hot spots, building exposure, LoS events, the flown corridor
## and hub buffers, as in the CesiumJS page.
##
## Keys: O buildings, G cycle cell metric, E exposure, V LoS events,
## J LoS events up to now only, C corridor, H hub buffers, Y next GIS set.

const METRICS := ["", "los_all", "los_enroute", "los_terminal", "traffic_s", "delay_idw_s", "hot"]
const METRIC_NAMES := {
	"los_all": "loss of separation, all", "los_enroute": "loss of separation, en-route",
	"los_terminal": "loss of separation, terminal", "traffic_s": "traffic (flight-seconds)",
	"delay_idw_s": "ground delay (s, IDW)", "hot": "hot spots (Gi*, all LoS)",
}
const HOT := {"hot99": Color("#b2182b"), "hot95": Color("#ef6548"), "hot90": Color("#fdb863")}
const TERMINAL := Color("#ffb000")
const ENROUTE := Color("#ff2d95")
const CORRIDOR := Color("#19c3d6")

var view: SwarmView
var link: SwarmLink

var show_buildings := true
var metric_index := 0
var show_exposure := false
var show_los := false
var los_up_to_now := false
var show_corridor := false
var show_rings := false
var set_index := 0
var legend: Array[String] = []

var _buildings_node: MeshInstance3D
var _gis_root: Node3D
var _los: MultiMeshInstance3D
var _los_events: Array = []
var _dirty := true
var _timer := 0.0


func setup(p_view: SwarmView, p_link: SwarmLink) -> void:
	view = p_view
	link = p_link
	link.buildings_received.connect(func(_m: Dictionary) -> void: _dirty = true)
	link.layers_received.connect(func(_m: Dictionary) -> void: _dirty = true)
	link.hello_received.connect(func(_m: Dictionary) -> void:
		set_index = 0
		_dirty = true)
	view.streamer.tile_ready.connect(func(_k: int) -> void: _dirty = true)
	_buildings_node = MeshInstance3D.new()
	_buildings_node.name = "Buildings"
	var bm := StandardMaterial3D.new()
	bm.vertex_color_use_as_albedo = true
	bm.vertex_color_is_srgb = true # Gazebo's greys are display values.
	bm.roughness = 0.9
	bm.cull_mode = BaseMaterial3D.CULL_DISABLED
	_buildings_node.material_override = bm
	add_child(_buildings_node)
	_gis_root = Node3D.new()
	_gis_root.name = "GIS"
	add_child(_gis_root)


func gis_set() -> Dictionary:
	if link.layers.is_empty():
		return {}
	return link.layers[set_index % link.layers.size()]


func building_count() -> int:
	return (link.buildings.get("b", []) as Array).size() if not link.buildings.is_empty() else 0


func _process(delta: float) -> void:
	_timer -= delta
	if _dirty and _timer <= 0.0 and not link.hello.is_empty():
		_dirty = false
		_timer = 1.0 # Terrain keeps arriving: rebuild at most once a second.
		_rebuild()
	if _los != null and los_up_to_now:
		_update_los_visibility()


# ---------------------------------------------------------------- geometry helpers

## Sequential one-hue ramp, as the page's `seq`: light at 0, dark at vmax.
static func seq_color(hue: float, v: float, vmax: float, alpha: float) -> Color:
	var t := clampf(v / (vmax if vmax > 0.0 else 1.0), 0.0, 1.0)
	return hsl(hue, 0.9, 0.86 - 0.5 * t, alpha)


static func hsl(h: float, s: float, l: float, a: float = 1.0) -> Color:
	var c := (1.0 - absf(2.0 * l - 1.0)) * s
	var hp := fposmod(h, 1.0) * 6.0
	var x := c * (1.0 - absf(fmod(hp, 2.0) - 1.0))
	var rgb := Vector3.ZERO
	if hp < 1.0: rgb = Vector3(c, x, 0)
	elif hp < 2.0: rgb = Vector3(x, c, 0)
	elif hp < 3.0: rgb = Vector3(0, c, x)
	elif hp < 4.0: rgb = Vector3(0, x, c)
	elif hp < 5.0: rgb = Vector3(x, 0, c)
	else: rgb = Vector3(c, 0, x)
	var m := l - c / 2.0
	return Color(rgb.x + m, rgb.y + m, rgb.z + m, a)


## Adds an extruded footprint (walls and roof) to a SurfaceTool. `ring` is a
## list of [x, y] sim points (x east, y north), heights are Godot y values.
static func add_prism(st: SurfaceTool, ring: Array, y0: float, y1: float, color: Color,
		roof_lighten: float = 0.15) -> bool:
	var poly := PackedVector2Array()
	for p: Array in ring:
		poly.append(Vector2(float(p[0]), float(p[1])))
	if poly.size() < 3:
		return false
	var tris := Geometry2D.triangulate_polygon(poly)
	if tris.is_empty():
		return false
	st.set_color(color)
	for i in poly.size():
		var a := poly[i]
		var b := poly[(i + 1) % poly.size()]
		var a0 := Vector3(a.x, y0, -a.y)
		var b0 := Vector3(b.x, y0, -b.y)
		var a1 := Vector3(a.x, y1, -a.y)
		var b1 := Vector3(b.x, y1, -b.y)
		for v: Vector3 in [a0, b0, b1, a0, b1, a1]:
			st.add_vertex(v)
	var roof := color.lightened(roof_lighten)
	st.set_color(roof)
	for i in tris.size():
		var p := poly[tris[i]]
		st.add_vertex(Vector3(p.x, y1, -p.y))
	st.set_color(color)
	return true


## A flat polygon a little above the terrain (cells, corridor).
static func add_drape(st: SurfaceTool, ring: Array, y: float, color: Color) -> bool:
	var poly := PackedVector2Array()
	for p: Array in ring:
		poly.append(Vector2(float(p[0]), float(p[1])))
	var tris := Geometry2D.triangulate_polygon(poly)
	if tris.is_empty():
		return false
	st.set_color(color)
	for i in tris.size():
		var p := poly[tris[i]]
		st.add_vertex(Vector3(p.x, y, -p.y))
	return true


## Lowest terrain height under a footprint's corners and centroid.
func _ring_ground_min(ring: Array) -> float:
	var g := _ring_ground(ring)
	for p: Array in ring:
		g = minf(g, view.ground_at(float(p[0]), -float(p[1])))
	return g


## Gazebo's building grey (swarm_sim.osm._building_visual): 0.55-0.80 by OSM id,
## slightly warm. (id * 2654435761) % 1000, without 64-bit overflow.
static func gazebo_shade(osm_id: int) -> Color:
	var v := posmod(posmod(osm_id, 1000) * 761, 1000)
	var shade := 0.55 + 0.25 * v / 1000.0
	return Color(shade, shade * 0.97, shade * 0.92)


func _ring_ground(ring: Array) -> float:
	var cx := 0.0
	var cy := 0.0
	for p: Array in ring:
		cx += float(p[0])
		cy += float(p[1])
	var n := maxf(ring.size(), 1)
	return view.ground_at(cx / n, -cy / n)


func _transparent_material() -> StandardMaterial3D:
	var m := StandardMaterial3D.new()
	m.vertex_color_use_as_albedo = true
	m.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	m.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	m.cull_mode = BaseMaterial3D.CULL_DISABLED
	return m


# ---------------------------------------------------------------- building

func _rebuild() -> void:
	_build_buildings()
	_build_gis()


func _build_buildings() -> void:
	_buildings_node.visible = show_buildings
	var list: Array = link.buildings.get("b", []) if not link.buildings.is_empty() else []
	if list.is_empty():
		_buildings_node.mesh = null
		return
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	st.set_smooth_group(-1) # Flat faces: crisp edges like Gazebo's boxes.
	var any := false
	for b: Dictionary in list:
		var ring: Array = b.get("ring", [])
		var g := _ring_ground(ring)
		var base := float(b.get("base", 0.0))
		var y0 := g + base if base > 0.0 else _ring_ground_min(ring) - 0.3
		var top := maxf(float(b.get("top", 0.0)), base + 0.5)
		any = add_prism(st, ring, y0, g + top, gazebo_shade(int(b.get("id", 0))), 0.0) or any
	if not any:
		_buildings_node.mesh = null
		return
	st.generate_normals()
	_buildings_node.mesh = st.commit()


func _build_gis() -> void:
	for c in _gis_root.get_children():
		c.queue_free()
	_los = null
	legend.clear()
	var L := gis_set()
	if L.is_empty():
		return
	legend.append("GIS %s (%d of %d)   G cells: %s   E exposure %s   V LoS %s%s   C corridor %s   H hub buffers %s   Y next set" % [
		str(L.get("name", "")), set_index % link.layers.size() + 1, link.layers.size(),
		METRIC_NAMES.get(METRICS[metric_index], "off"), _on(show_exposure), _on(show_los),
		" (up to now, J)" if los_up_to_now else " (J: up to now)", _on(show_corridor), _on(show_rings)])
	var cells: Array = L.get("cells", [])
	var metric: String = METRICS[metric_index]
	if metric != "" and not cells.is_empty():
		var st := SurfaceTool.new()
		st.begin(Mesh.PRIMITIVE_TRIANGLES)
		var n := 0
		if metric == "hot":
			var counts := {}
			for c: Dictionary in cells:
				var k := str(c.get("los_all_class", ""))
				if not HOT.has(k):
					continue
				counts[k] = int(counts.get(k, 0)) + 1
				var ring: Array = c.get("ring", [])
				if add_drape(st, ring, _ring_ground(ring) + 1.0, Color(HOT[k], 0.6)):
					n += 1
			var parts := PackedStringArray()
			for k: String in counts:
				parts.append("%s %d" % [k, counts[k]])
			legend.append("  50 m cells, Gi* hot spots: " + (", ".join(parts) if not parts.is_empty() else "none"))
		else:
			var vmax := 0.0
			for c: Dictionary in cells:
				vmax = maxf(vmax, float(c.get(metric, 0.0)))
			for c: Dictionary in cells:
				var v := float(c.get(metric, 0.0))
				if v <= 0.0:
					continue
				var ring: Array = c.get("ring", [])
				if add_drape(st, ring, _ring_ground(ring) + 1.0, seq_color(0.74, v, vmax, 0.6)):
					n += 1
			legend.append("  50 m cells, %s: light 0 ... dark %.0f" % [METRIC_NAMES[metric], vmax])
		if n > 0:
			_add_mesh(st, "Cells")
	if show_exposure:
		var blds: Array = L.get("buildings", [])
		var nmax := 0.0
		for b: Dictionary in blds:
			nmax = maxf(nmax, float(b.get("n", 0)))
		var st := SurfaceTool.new()
		st.begin(Mesh.PRIMITIVE_TRIANGLES)
		var any := false
		for b: Dictionary in blds:
			var ring: Array = b.get("ring", [])
			var g := _ring_ground(ring)
			any = add_prism(st, ring, g, g + maxf(float(b.get("h", 1.0)), 1.0) + 0.3,
					seq_color(0.07, float(b.get("n", 0)), nmax, 0.62)) or any
		if any:
			_add_mesh(st, "Exposure")
		legend.append("  building exposure, flights within 50 m: light 1 ... dark %d (%d buildings)" % [int(nmax), blds.size()])
	if show_corridor:
		_add_lines(L.get("corridor", []), CORRIDOR, "Corridor", true)
		legend.append("  flown-corridor footprint (20 m), cyan")
	if show_rings:
		_add_lines(L.get("rings", []), Color.WHITE, "HubBuffers", false)
		legend.append("  hub buffers 40 / 100 / 250 m, white")
	if show_los:
		_build_los(L.get("los", []))


func _add_mesh(st: SurfaceTool, node_name: String) -> void:
	var mi := MeshInstance3D.new()
	mi.name = node_name
	mi.mesh = st.commit()
	mi.material_override = _transparent_material()
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_gis_root.add_child(mi)


## Outlines of rings (and holes) a little above the ground; the corridor also
## gets a translucent fill where it has no holes.
func _add_lines(items: Array, color: Color, node_name: String, fill: bool) -> void:
	var im := ImmediateMesh.new()
	var fill_st := SurfaceTool.new()
	fill_st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var filled := false
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	var lines := 0
	for it: Dictionary in items:
		var rings: Array = [it.get("ring", [])]
		rings.append_array(it.get("holes", []))
		for ring: Array in rings:
			for i in ring.size():
				var a: Array = ring[i]
				var b: Array = ring[(i + 1) % ring.size()]
				im.surface_set_color(color)
				im.surface_add_vertex(view.sim_to_local(float(a[0]), float(a[1]), 1.5))
				im.surface_set_color(color)
				im.surface_add_vertex(view.sim_to_local(float(b[0]), float(b[1]), 1.5))
				lines += 1
		if fill and (it.get("holes", []) as Array).is_empty():
			var ring0: Array = it.get("ring", [])
			filled = add_drape(fill_st, ring0, _ring_ground(ring0) + 0.8, Color(color, 0.22)) or filled
	if lines == 0:
		return
	im.surface_end()
	var mi := MeshInstance3D.new()
	mi.name = node_name
	mi.mesh = im
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.vertex_color_use_as_albedo = true
	mi.material_override = mat
	_gis_root.add_child(mi)
	if filled:
		_add_mesh(fill_st, node_name + "Fill")


func _build_los(events: Array) -> void:
	_los_events = events
	_los = MultiMeshInstance3D.new()
	_los.name = "LoSEvents"
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_colors = true
	var sphere := SphereMesh.new()
	sphere.radius = 1.0
	sphere.height = 2.0
	sphere.radial_segments = 12
	sphere.rings = 6
	mm.mesh = sphere
	mm.instance_count = events.size()
	var nt := 0
	for i in events.size():
		var e: Dictionary = events[i]
		var p: Array = e.get("p", [0, 0, 0])
		var r := 2.0 + 4.0 * maxf(0.0, 30.0 - float(e.get("d", 30.0))) / 30.0 # Bigger = closer.
		var terminal := bool(e.get("terminal", false))
		if terminal:
			nt += 1
		mm.set_instance_transform(i, Transform3D(Basis.from_scale(Vector3.ONE * r),
				view.sim_to_local(float(p[0]), float(p[1]), float(p[2]))))
		mm.set_instance_color(i, TERMINAL if terminal else ENROUTE)
	_los.multimesh = mm
	var mat := StandardMaterial3D.new()
	mat.vertex_color_use_as_albedo = true
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_los.material_override = mat
	_gis_root.add_child(_los)
	legend.append("  LoS events (bigger = closer): amber terminal %d, magenta en-route %d" % [nt, events.size() - nt])
	_update_los_visibility()


## "Up to now" hides events after the replay time, by shrinking them to nothing.
func _update_los_visibility() -> void:
	if _los == null:
		return
	var mm := _los.multimesh
	var visible := 0
	for i in _los_events.size():
		var e: Dictionary = _los_events[i]
		var show := not los_up_to_now or float(e.get("t0", 0.0)) <= view.sim_t
		var p: Array = e.get("p", [0, 0, 0])
		var r := 2.0 + 4.0 * maxf(0.0, 30.0 - float(e.get("d", 30.0))) / 30.0
		mm.set_instance_transform(i, Transform3D(Basis.from_scale(Vector3.ONE * (r if show else 0.0001)),
				view.sim_to_local(float(p[0]), float(p[1]), float(p[2]))))
		if show:
			visible += 1
	_los.visible = visible > 0


static func _on(flag: bool) -> String:
	return "on" if flag else "off"


func _unhandled_input(event: InputEvent) -> void:
	if not (event is InputEventKey) or not event.pressed or event.echo:
		return
	match (event as InputEventKey).keycode:
		KEY_O:
			show_buildings = not show_buildings
			_buildings_node.visible = show_buildings
			return
		KEY_G:
			metric_index = (metric_index + 1) % METRICS.size()
		KEY_E:
			show_exposure = not show_exposure
		KEY_V:
			show_los = not show_los
		KEY_J:
			los_up_to_now = not los_up_to_now
		KEY_C:
			show_corridor = not show_corridor
		KEY_H:
			show_rings = not show_rings
		KEY_Y:
			set_index += 1
		_:
			return
	_build_gis()
