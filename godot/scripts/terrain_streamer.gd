class_name TerrainStreamer
extends Node3D
## Streams elevation tiles around the camera, builds meshes on worker
## threads, and shows the best available level of detail without overlaps.
##
## Display rule for each quadtree node the camera wants split: if all four
## children can be drawn, draw them; otherwise draw this tile (if loaded) so
## there is never a hole or an overlap while finer tiles load.
##
## Elevation comes from elevation_url, or from the detail source (1 m tiles)
## inside its bounds. Tiles deeper than a source's deepest zoom are cut out of
## that zoom's tile, for elevation and imagery alike. Imagery likewise comes
## from the sharp imagery_detail tiles (NAIP, 0.5 m) inside their bounds and
## from imagery_url elsewhere or where a sharp tile is missing. Visible tiles within
## collision_radius_m of the camera get height-map collision (StaticBody3D).

signal tile_ready(key: int)

const LAYER_ELEVATION := "elevation"
const LAYER_IMAGERY := "imagery"
const LAYER_DETAIL := "elevation_detail"
const LAYER_IMAGERY_DETAIL := "imagery_detail"
## Collision bodies created per streaming pass (spreads the cost).
const COLLIDERS_PER_PASS := 16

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
	"visible_detail": 0,
	"detail_missing": 0,
	"colliders": 0,
	"imagery_tiles": 0,
	"visible_imagery_detail": 0,
	"imagery_detail_missing": 0,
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
## Fetch id (layer:src_key) -> {entry key: true} waiting on that source tile.
var _waiting := {}
## Imagery "layer:source key" -> ImageryTile, shared by the tiles cut out of it.
var _imagery := {}
## Entry key -> StaticBody3D for tiles with collision.
var _colliders := {}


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
	## Elevation source (see TerrainConfig.elevation_source).
	var src_layer := ""
	var src_key := -1
	var src_rect := Vector3(0.0, 0.0, 1.0) ## u0, v0, span
	var use_base := false
	var from_detail := false
	var img_key := -1
	var img_layer := ""
	var img_rect := Vector3(0.0, 0.0, 1.0)
	## Set when this tile's sharp imagery turned out missing: use imagery_url.
	var img_use_base := false


class ImageryTile:
	var state := State.NONE
	var texture: Texture2D


func setup(p_config: TerrainConfig, p_camera: Node3D) -> void:
	config = p_config
	camera = p_camera
	frame = GeoFrame.new(config.center_lat, config.center_lon)
	cache = TileCache.new(config.cache_dir, config.cache_enabled)
	fetcher = TileFetcher.new()
	fetcher.name = "TileFetcher"
	add_child(fetcher)
	var templates := {LAYER_ELEVATION: config.elevation_url, LAYER_IMAGERY: config.imagery_url,
		LAYER_DETAIL: config.detail_url if config.has_detail() else "",
		LAYER_IMAGERY_DETAIL: config.imagery_detail_url if config.has_imagery_detail() else ""}
	if config.has_detail():
		print("Terrain detail: %s, zoom %d-%d (meshes to %d)" % [config.detail_url, config.detail_min_zoom,
				config.detail_max_zoom, config.detail_mesh_max_zoom])
	elif not config.detail_url.is_empty():
		print("Terrain detail: no tiles.json for %s (build them with scripts/build_dem_tiles.py); using elevation_url only."
				% config.detail_url)
	if config.has_imagery_detail():
		print("Imagery detail: %s, zoom %d-%d" % [config.imagery_detail_url, config.imagery_detail_min_zoom,
				config.imagery_detail_max_zoom])
	elif not config.imagery_detail_url.is_empty():
		print("Imagery detail: no tiles.json for %s (build them with scripts/build_naip_tiles.py); using imagery_url only."
				% config.imagery_detail_url)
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
	_waiting.clear()
	_imagery.clear()
	for key: int in _colliders:
		(_colliders[key] as Node).queue_free()
	_colliders.clear()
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
	_update_collision(cam)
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
			_request_elevation(e, dist)
		State.REQUESTED:
			# Renews the priority, or re-queues it if it was dropped as stale.
			_request_elevation(e, dist)
		State.FAILED:
			if _now() >= e.retry_at_s:
				e.state = State.REQUESTED
				_request_elevation(e, dist)


func _request_elevation(e: TileEntry, dist: float) -> void:
	var src := config.elevation_source(e.key, e.use_base)
	e.src_layer = src["layer"]
	e.src_key = src["src_key"]
	e.src_rect = Vector3(src["u0"], src["v0"], src["span"])
	var id := _fetch_id(e.src_layer, e.src_key)
	if not _waiting.has(id):
		_waiting[id] = {}
	_waiting[id][e.key] = true
	fetcher.request(e.src_layer, e.src_key, _priority(e.key, dist))


static func _fetch_id(layer: String, key: int) -> String:
	return layer + ":" + str(key)


## Entries waiting on a fetched source tile (and still wanting it).
func _take_waiting(layer: String, src_key: int) -> Array[TileEntry]:
	var out: Array[TileEntry] = []
	var waiting: Dictionary = _waiting.get(_fetch_id(layer, src_key), {})
	_waiting.erase(_fetch_id(layer, src_key))
	for key: int in waiting:
		var e: TileEntry = _entries.get(key)
		if e != null and e.state == State.REQUESTED and e.src_layer == layer and e.src_key == src_key:
			out.append(e)
	return out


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
	if config.imagery_url.is_empty() and not config.has_imagery_detail():
		return
	if e.img_key < 0:
		var src := config.imagery_source(e.key, e.img_use_base)
		if src["layer"] == LAYER_IMAGERY and config.imagery_url.is_empty():
			return
		e.img_layer = src["layer"]
		e.img_key = src["key"]
		e.img_rect = src["rect"]
	var id := _img_id(e.img_layer, e.img_key)
	var tile: ImageryTile = _imagery.get(id)
	if tile == null:
		tile = ImageryTile.new()
		_imagery[id] = tile
	match tile.state:
		State.READY:
			_apply_texture(e)
		State.FAILED:
			if e.img_layer == LAYER_IMAGERY_DETAIL:
				_imagery_fallback(e)
		State.NONE, State.REQUESTED:
			tile.state = State.REQUESTED
			var dist := TileQuadtree.distance_to_tile(frame, e.key, cam, _height_range(e.key))
			fetcher.request(e.img_layer, e.img_key, _priority(e.key, dist) + 1.0)


static func _img_id(layer: String, key: int) -> String:
	return layer + ":" + str(key)


## No sharp tile here: this tile uses imagery_url from now on (picked up on
## the next streaming pass).
func _imagery_fallback(e: TileEntry) -> void:
	e.img_use_base = true
	e.img_key = -1
	_update_timer = 0.0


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
		_remove_collider(e.key)
		_entries.erase(e.key)
		_visible.erase(e.key)
	stats["evicted"] += to_remove.size()
	if not to_remove.is_empty():
		# Drop imagery no remaining tile uses (in flight ones stay until done).
		var used := {}
		for key: int in _entries:
			var en: TileEntry = _entries[key]
			used[_img_id(en.img_layer, en.img_key)] = true
		for id: String in _imagery.keys():
			var tile: ImageryTile = _imagery[id]
			# Missing sharp tiles stay known as missing, so they are not asked for again.
			if not used.has(id) and tile.state != State.REQUESTED and tile.state != State.FAILED:
				_imagery.erase(id)
		for id: String in _waiting.keys():
			var waiting: Dictionary = _waiting[id]
			for key: int in waiting.keys():
				if not _entries.has(key):
					waiting.erase(key)
			if waiting.is_empty():
				_waiting.erase(id)


func _on_fetched(layer: String, key: int, bytes: PackedByteArray, _from_cache: bool) -> void:
	if layer == LAYER_IMAGERY or layer == LAYER_IMAGERY_DETAIL:
		var tile: ImageryTile = _imagery.get(_img_id(layer, key))
		if tile == null:
			return
		var img := TileMeshBuilder.decode_image(bytes)
		if img == null:
			_on_failed(layer, key, -1)
			return
		img.generate_mipmaps()
		tile.texture = ImageTexture.create_from_image(img)
		tile.state = State.READY
		for k: int in _entries:
			var e: TileEntry = _entries[k]
			if e.img_key == key and e.img_layer == layer:
				_apply_texture(e)
		return
	# Elevation (base or detail): build every tile waiting on this source tile.
	for e in _take_waiting(layer, key):
		e.state = State.BUILDING
		e.from_detail = layer == LAYER_DETAIL
		var token := _next_token
		_next_token += 1
		var ground := frame.tile_ground_size(Geo.key_z(e.key))
		_tasks[token] = WorkerThreadPool.add_task(_build_task.bind(token, e.key, bytes, ground, e.src_rect),
				false, "terrain tile " + Geo.key_to_string(e.key))


func _on_failed(layer: String, key: int, code: int) -> void:
	if layer == LAYER_IMAGERY or layer == LAYER_IMAGERY_DETAIL:
		var tile: ImageryTile = _imagery.get(_img_id(layer, key))
		if tile != null:
			tile.state = State.FAILED
		if layer == LAYER_IMAGERY:
			stats["imagery_failed"] += 1
			return
		# No sharp tile here (outside the area you built): use imagery_url.
		stats["imagery_detail_missing"] += 1
		for k: int in _entries:
			var e: TileEntry = _entries[k]
			if e.img_key == key and e.img_layer == layer:
				_imagery_fallback(e)
		return
	for e in _take_waiting(layer, key):
		if layer == LAYER_DETAIL:
			# No detail tile here (outside the lidar, or not built): use the base terrain.
			e.use_base = true
			e.state = State.NONE
			stats["detail_missing"] += 1
			continue
		e.state = State.FAILED
		e.retry_at_s = _now() + RETRY_AFTER_S
		if code != 0:
			push_warning("Elevation tile %s failed (code %d)" % [Geo.key_to_string(key), code])
	if layer == LAYER_DETAIL:
		_update_timer = 0.0 # Request the fallback on the next frame.


## Runs on a worker thread: decode + mesh arrays only, no scene access.
func _build_task(token: int, key: int, bytes: PackedByteArray, ground: float, rect: Vector3) -> void:
	var t0 := Time.get_ticks_usec()
	var result := {}
	var img := TileMeshBuilder.decode_image(bytes)
	if img == null:
		result = {"error": "could not decode image"}
	else:
		result = TileMeshBuilder.build_from_image(img, config.elevation_encoding_id(), config.mesh_segments,
				ground, config.vertical_exaggeration, rect.x, rect.y, rect.z)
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
	if e.material == null or e.img_key < 0:
		return
	var tile: ImageryTile = _imagery.get(_img_id(e.img_layer, e.img_key))
	if tile == null or tile.texture == null:
		return
	if e.material.get_shader_parameter("albedo_tex") == tile.texture:
		return
	e.material.set_shader_parameter("albedo_tex", tile.texture)
	e.material.set_shader_parameter("uv_rect", Vector4(e.img_rect.x, e.img_rect.y, e.img_rect.z, e.img_rect.z))
	e.material.set_shader_parameter("has_texture", true)
	stats["imagery_applied"] += 1


## Ground elevation in scene units (meters x exaggeration) below a local
## position, from the finest loaded tile. NAN if nothing is loaded there.
func get_height_at(p: Vector3) -> float:
	if frame == null:
		return NAN
	var mx := frame.local_to_merc_x(p)
	var my := frame.local_to_merc_y(p)
	for z in range(config.deepest_zoom(), config.root_zoom - 1, -1):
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
	var detail := 0
	for key: int in _visible:
		if (_entries[key] as TileEntry).from_detail:
			detail += 1
	stats["visible_detail"] = detail
	var sharp := 0
	for key: int in _visible:
		var en: TileEntry = _entries[key]
		if en.img_layer == LAYER_IMAGERY_DETAIL and en.material != null \
				and _imagery.has(_img_id(en.img_layer, en.img_key)) \
				and (_imagery[_img_id(en.img_layer, en.img_key)] as ImageryTile).state == State.READY:
			sharp += 1
	stats["visible_imagery_detail"] = sharp
	stats["colliders"] = _colliders.size()
	stats["imagery_tiles"] = _imagery.size()


func _now() -> float:
	return Time.get_ticks_msec() / 1000.0


# --- Collision ---------------------------------------------------------------

## Keeps height-map collision on the visible tiles within collision_radius_m
## (horizontally) of the camera. Visible tiles never overlap, so the bodies
## form one continuous ground at the drawn level of detail.
func _update_collision(cam: Vector3) -> void:
	if not config.collision_enabled or config.collision_radius_m <= 0.0:
		for key: int in _colliders.keys():
			_remove_collider(key)
		return
	var r := config.collision_radius_m
	var want := {}
	for key: int in _visible:
		var rect := TileQuadtree.tile_rect(frame, key)
		var dx := maxf(maxf(rect.position.x - cam.x, 0.0), cam.x - rect.end.x)
		var dz := maxf(maxf(rect.position.y - cam.z, 0.0), cam.z - rect.end.y)
		if dx * dx + dz * dz <= r * r:
			want[key] = true
	for key: int in _colliders.keys():
		if not want.has(key):
			_remove_collider(key)
	var made := 0
	# Finest (nearest) tiles first, so the ground under the camera is solid first.
	var keys: Array = want.keys()
	keys.sort_custom(func(a: int, b: int) -> bool:
		return Geo.key_z(a) > Geo.key_z(b))
	for key: int in keys:
		if _colliders.has(key):
			continue
		if made >= COLLIDERS_PER_PASS:
			_update_timer = 0.0 # Continue on the next frame.
			break
		var e: TileEntry = _entries[key]
		var body := make_collider(e.heights, e.n, frame.tile_ground_size(Geo.key_z(key)),
				config.vertical_exaggeration, config.collision_layer)
		body.name = "Collision_" + Geo.key_to_string(key).replace("/", "_")
		body.position = frame.tile_origin_local(key)
		add_child(body)
		_colliders[key] = body
		made += 1


func _remove_collider(key: int) -> void:
	var body: Node = _colliders.get(key)
	if body != null:
		body.queue_free()
		_colliders.erase(key)


## True when tile `key` currently has collision.
func has_collision(key: int) -> bool:
	return _colliders.has(key)


## A StaticBody3D whose origin is the tile's north-west corner (like the
## tile's mesh), with a HeightMapShape3D matching the mesh vertices exactly.
## Heights are stored divided by the cell size and the shape scaled uniformly
## by it, because collision shapes do not support non-uniform scale.
static func make_collider(heights: PackedFloat32Array, n: int, ground_size: float, exaggeration: float,
		layer: int = 1) -> StaticBody3D:
	var step := ground_size / float(n - 1)
	var data := PackedFloat32Array()
	data.resize(n * n)
	for i in n * n:
		data[i] = heights[i] * exaggeration / step
	var shape := HeightMapShape3D.new()
	shape.map_width = n
	shape.map_depth = n
	shape.map_data = data
	var cs := CollisionShape3D.new()
	cs.shape = shape
	cs.scale = Vector3.ONE * step
	# The shape is centred on its node; the tile's origin is its NW corner.
	cs.position = Vector3(ground_size * 0.5, 0.0, ground_size * 0.5)
	var body := StaticBody3D.new()
	body.collision_layer = layer
	body.collision_mask = 0
	body.add_child(cs)
	return body
