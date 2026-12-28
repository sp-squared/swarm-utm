class_name TerrainStreamer
extends Node3D
## Streams elevation tiles around the camera, builds meshes on worker
## threads, and shows the best available level of detail without overlaps.
##
## Display rule for each quadtree node the camera wants split: if all four
## children can be drawn, draw them; otherwise draw this tile (if loaded) so
## there is never a hole or an overlap while finer tiles load.

signal tile_ready(key: int)

const LAYER_ELEVATION := "elevation"
const LAYER_IMAGERY := "imagery"

enum State { NONE, REQUESTED, BUILDING, READY, FAILED }

const RETRY_AFTER_S := 30.0
const LOD_TINTS := [
	Color(1.0, 0.6, 0.6), Color(0.6, 1.0, 0.6), Color(0.6, 0.6, 1.0),
	Color(1.0, 1.0, 0.5), Color(1.0, 0.5, 1.0), Color(0.5, 1.0, 1.0),
]

var config: TerrainConfig
var frame: GeoFrame
var cache: TileCache
var fetcher: TileFetcher
var camera: Node3D

var stats := {
	"passes": 0,
	"visible": 0,
	"ready": 0,
	"building": 0,
	"requested": 0,
	"failed": 0,
	"entries": 0,
	"meshes_built": 0,
	"build_ms_total": 0.0,
	"build_ms_max": 0.0,
	"imagery_applied": 0,
	"imagery_failed": 0,
	"evicted": 0,
	"visible_by_zoom": {},
}

var _shader: Shader = preload("res://shaders/terrain.gdshader")
var _entries := {} ## key -> TileEntry
var _visible := {} ## key -> true
var _pass_id := 0
var _update_timer := 0.0
var _mutex := Mutex.new()
var _results: Array[Dictionary] = []
var _tasks := {} ## token -> WorkerThreadPool task id
var _next_token := 0


class TileEntry:
	var key: int
	var state := State.NONE
	var node: MeshInstance3D
	var material: ShaderMaterial
	var heights: PackedFloat32Array
	var n := 0
	var h_min := 0.0
	var h_max := 0.0
	var has_range := false
	var last_pass := 0
	var last_used_s := 0.0
	var retry_at_s := 0.0
	var imagery_state := State.NONE
	var imagery_texture: Texture2D


func setup(p_config: TerrainConfig, p_camera: Node3D) -> void:
	config = p_config
	camera = p_camera
	frame = GeoFrame.new(config.center_lat, config.center_lon)
	cache = TileCache.new(config.cache_dir, config.cache_enabled)
	fetcher = TileFetcher.new()
	fetcher.name = "TileFetcher"
	add_child(fetcher)
	var templates := {LAYER_ELEVATION: config.elevation_url, LAYER_IMAGERY: config.imagery_url}
	fetcher.setup(cache, templates, config.max_concurrent_requests, config.user_agent, config.offline,
			config.resolve_proxy())
	fetcher.fetched.connect(_on_fetched)
	fetcher.failed.connect(_on_failed)


## Moves the scene origin to a new lat/lon: drops every tile and starts over.
## (Work already in flight for the old tiles is ignored when it finishes.)
func recenter(lat: float, lon: float) -> void:
	config.center_lat = lat
	config.center_lon = lon
	frame = GeoFrame.new(lat, lon)
	for key: int in _entries:
		var e: TileEntry = _entries[key]
		if e.node != null:
			e.node.queue_free()
	_entries.clear()
	_visible.clear()
	_update_timer = 0.0


func _exit_tree() -> void:
	for token: int in _tasks:
		WorkerThreadPool.wait_for_task_completion(_tasks[token])
	_tasks.clear()


func _process(delta: float) -> void:
	if config == null:
		return
	_integrate_results()
	_update_timer -= delta
	if _update_timer <= 0.0:
		_update_timer = config.update_interval_s
		update_now()


## Re-runs tile selection immediately.
func update_now() -> void:
	if camera == null:
		return
	_pass_id += 1
	stats["passes"] = _pass_id
	fetcher.begin_pass()
	var cam := camera.global_position - global_position
	var wanted := {}
	for root in TileQuadtree.root_tiles(frame, cam, config):
		_visit(root, cam, wanted)
	_apply_visibility(wanted, cam)
	_evict()
	_update_stats()


func _visit(key: int, cam: Vector3, out: Dictionary) -> bool:
	var e := _get_entry(key)
	e.last_pass = _pass_id
	e.last_used_s = _now()
	var dist := TileQuadtree.distance_to_tile(frame, key, cam, _height_range(key))
	_ensure_requested(e, dist)

	if TileQuadtree.should_split(frame, key, dist, config):
		var child_out := {}
		var all_ok := true
		for child in Geo.child_keys(key):
			if not _visit(child, cam, child_out):
				all_ok = false
		if all_ok:
			out.merge(child_out)
			return true
		if e.state == State.READY:
			out[key] = true
			return true
		out.merge(child_out) # Partial cover until something coarser is ready.
		return false

	if e.state == State.READY:
		out[key] = true
		return true
	return false


func _get_entry(key: int) -> TileEntry:
	var e: TileEntry = _entries.get(key)
	if e == null:
		e = TileEntry.new()
		e.key = key
		_entries[key] = e
	return e


## Own height range once loaded, else the nearest loaded ancestor's.
func _height_range(key: int) -> Vector2:
	var k := key
	while k >= 0:
		var e: TileEntry = _entries.get(k)
		if e != null and e.has_range:
			return Vector2(e.h_min, e.h_max) * config.vertical_exaggeration
		if Geo.key_z(k) <= config.root_zoom:
			break
		k = Geo.parent_key(k)
	return Vector2.ZERO


func _priority(key: int, dist: float) -> float:
	# Near first; at equal distance (e.g. tiles under the camera) coarse first.
	return dist + float(Geo.key_z(key))


func _ensure_requested(e: TileEntry, dist: float) -> void:
	match e.state:
		State.NONE:
			e.state = State.REQUESTED
			fetcher.request(LAYER_ELEVATION, e.key, _priority(e.key, dist))
		State.REQUESTED:
			# Renews the priority, or re-queues it if it was dropped as stale.
			fetcher.request(LAYER_ELEVATION, e.key, _priority(e.key, dist))
		State.FAILED:
			if _now() >= e.retry_at_s:
				e.state = State.REQUESTED
				fetcher.request(LAYER_ELEVATION, e.key, _priority(e.key, dist))


func _apply_visibility(wanted: Dictionary, cam: Vector3) -> void:
	for key: int in _visible:
		if not wanted.has(key):
			var e: TileEntry = _entries.get(key)
			if e != null and e.node != null:
				e.node.visible = false
	for key: int in wanted:
		var e: TileEntry = _entries[key]
		e.node.visible = true
		_ensure_imagery(e, cam)
	_visible = wanted


func _ensure_imagery(e: TileEntry, cam: Vector3) -> void:
	if config.imagery_url.is_empty() or Geo.key_z(e.key) > config.imagery_max_zoom:
		return
	if e.imagery_state == State.NONE or e.imagery_state == State.REQUESTED:
		e.imagery_state = State.REQUESTED
		var dist := TileQuadtree.distance_to_tile(frame, e.key, cam, _height_range(e.key))
		fetcher.request(LAYER_IMAGERY, e.key, _priority(e.key, dist) + 1.0)


func _evict() -> void:
	var now := _now()
	var unused: Array[TileEntry] = []
	for key: int in _entries:
		var e: TileEntry = _entries[key]
		if e.last_pass != _pass_id:
			unused.append(e)
	var to_remove: Array[TileEntry] = []
	for e in unused:
		if now - e.last_used_s > config.unload_after_s:
			to_remove.append(e)
	var ready_count := 0
	for key: int in _entries:
		if (_entries[key] as TileEntry).state == State.READY:
			ready_count += 1
	var over := ready_count - to_remove.size() - config.max_loaded_tiles
	if over > 0:
		unused.sort_custom(func(a: TileEntry, b: TileEntry) -> bool: return a.last_used_s < b.last_used_s)
		for e in unused:
			if over <= 0:
				break
			if e.state == State.READY and not to_remove.has(e):
				to_remove.append(e)
				over -= 1
	for e in to_remove:
		if e.node != null:
			e.node.queue_free()
		_entries.erase(e.key)
		_visible.erase(e.key)
	stats["evicted"] += to_remove.size()


func _on_fetched(layer: String, key: int, bytes: PackedByteArray, _from_cache: bool) -> void:
	var e: TileEntry = _entries.get(key)
	if e == null:
		return
	if layer == LAYER_ELEVATION:
		if e.state != State.REQUESTED:
			return
		e.state = State.BUILDING
		var token := _next_token
		_next_token += 1
		var ground := frame.tile_ground_size(Geo.key_z(key))
		_tasks[token] = WorkerThreadPool.add_task(_build_task.bind(token, key, bytes, ground),
				false, "terrain tile " + Geo.key_to_string(key))
	elif layer == LAYER_IMAGERY:
		var img := TileMeshBuilder.decode_image(bytes)
		if img == null:
			e.imagery_state = State.FAILED
			stats["imagery_failed"] += 1
			return
		img.generate_mipmaps()
		e.imagery_texture = ImageTexture.create_from_image(img)
		e.imagery_state = State.READY
		_apply_texture(e)


func _on_failed(layer: String, key: int, code: int) -> void:
	var e: TileEntry = _entries.get(key)
	if e == null:
		return
	if layer == LAYER_ELEVATION:
		e.state = State.FAILED
		e.retry_at_s = _now() + RETRY_AFTER_S
		if code != 0:
			push_warning("Elevation tile %s failed (code %d)" % [Geo.key_to_string(key), code])
	else:
		e.imagery_state = State.FAILED
		stats["imagery_failed"] += 1


## Runs on a worker thread: decode + mesh arrays only, no scene access.
func _build_task(token: int, key: int, bytes: PackedByteArray, ground: float) -> void:
	var t0 := Time.get_ticks_usec()
	var result := {}
	var img := TileMeshBuilder.decode_image(bytes)
	if img == null:
		result = {"error": "could not decode image"}
	else:
		result = TileMeshBuilder.build_from_image(img, config.elevation_encoding_id(), config.mesh_segments,
				ground, config.vertical_exaggeration)
	result["key"] = key
	result["token"] = token
	result["build_ms"] = (Time.get_ticks_usec() - t0) / 1000.0
	_mutex.lock()
	_results.append(result)
	_mutex.unlock()


func _integrate_results() -> void:
	_mutex.lock()
	var batch: Array[Dictionary] = []
	while not _results.is_empty() and batch.size() < config.meshes_per_frame:
		batch.append(_results.pop_front())
	_mutex.unlock()
	if batch.is_empty():
		return
	for r in batch:
		var token: int = r["token"]
		if _tasks.has(token):
			WorkerThreadPool.wait_for_task_completion(_tasks[token])
			_tasks.erase(token)
		var key: int = r["key"]
		var e: TileEntry = _entries.get(key)
		if e == null or e.state != State.BUILDING:
			continue # Evicted while building.
		if r.has("error"):
			e.state = State.FAILED
			e.retry_at_s = _now() + RETRY_AFTER_S
			push_warning("Elevation tile %s: %s" % [Geo.key_to_string(key), r["error"]])
			continue
		_create_node(e, r)
		var ms: float = r["build_ms"]
		stats["meshes_built"] += 1
		stats["build_ms_total"] += ms
		stats["build_ms_max"] = maxf(stats["build_ms_max"], ms)
		tile_ready.emit(key)
	_update_timer = 0.0 # Show new tiles on the next frame.


func _create_node(e: TileEntry, r: Dictionary) -> void:
	e.heights = r["heights"]
	e.n = r["n"]
	e.h_min = r["h_min"]
	e.h_max = r["h_max"]
	e.has_range = true
	e.material = ShaderMaterial.new()
	e.material.shader = _shader
	e.material.set_shader_parameter("exaggeration", config.vertical_exaggeration)
	if config.debug_lod_colors:
		e.material.set_shader_parameter("tint", LOD_TINTS[Geo.key_z(e.key) % LOD_TINTS.size()])
	var mi := MeshInstance3D.new()
	mi.name = "Tile_" + Geo.key_to_string(e.key).replace("/", "_")
	mi.mesh = TileMeshBuilder.to_array_mesh(r)
	mi.material_override = e.material
	mi.position = frame.tile_origin_local(e.key)
	mi.visible = false
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	add_child(mi)
	e.node = mi
	e.state = State.READY
	_apply_texture(e)


func _apply_texture(e: TileEntry) -> void:
	if e.material == null or e.imagery_texture == null:
		return
	e.material.set_shader_parameter("albedo_tex", e.imagery_texture)
	e.material.set_shader_parameter("has_texture", true)
	stats["imagery_applied"] += 1


## Ground elevation in scene units (meters x exaggeration) below a local
## position, from the finest loaded tile. NAN if nothing is loaded there.
func get_height_at(p: Vector3) -> float:
	if frame == null:
		return NAN
	var mx := frame.local_to_merc_x(p)
	var my := frame.local_to_merc_y(p)
	for z in range(config.max_zoom, config.root_zoom - 1, -1):
		var x := Geo.merc_to_tile_x(mx, z)
		var y := Geo.merc_to_tile_y(my, z)
		var e: TileEntry = _entries.get(Geo.make_key(z, x, y))
		if e == null or e.state != State.READY:
			continue
		var size := Geo.tile_size_merc(z)
		var u := (mx - Geo.tile_west(z, x)) / size
		var v := (Geo.tile_north(z, y) - my) / size
		return TileMeshBuilder.sample_grid(e.heights, e.n, u, v) * config.vertical_exaggeration
	return NAN


func _update_stats() -> void:
	var counts := {State.NONE: 0, State.REQUESTED: 0, State.BUILDING: 0, State.READY: 0, State.FAILED: 0}
	for key: int in _entries:
		counts[(_entries[key] as TileEntry).state] += 1
	stats["entries"] = _entries.size()
	stats["ready"] = counts[State.READY]
	stats["building"] = counts[State.BUILDING]
	stats["requested"] = counts[State.REQUESTED]
	stats["failed"] = counts[State.FAILED]
	stats["visible"] = _visible.size()
	var by_zoom := {}
	for key: int in _visible:
		var z := Geo.key_z(key)
		by_zoom[z] = int(by_zoom.get(z, 0)) + 1
	stats["visible_by_zoom"] = by_zoom


func _now() -> float:
	return Time.get_ticks_msec() / 1000.0
