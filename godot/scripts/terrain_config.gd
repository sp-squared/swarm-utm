class_name TerrainConfig
extends RefCounted
## All tunable settings. Defaults here, values from terrain_config.cfg,
## then command-line overrides (arguments after `--`).

var location_name := "Downtown Redlands, California"
var center_lat := 34.0556
var center_lon := -117.1825
var start_altitude_m := 3000.0
var start_offset_south_m := 5000.0

var root_zoom := 10
var max_zoom := 15
var view_radius_m := 40000.0
var lod_factor := 2.0
var mesh_segments := 64
var max_concurrent_requests := 6
var max_loaded_tiles := 1000
var unload_after_s := 15.0
var meshes_per_frame := 4
var update_interval_s := 0.1

var vertical_exaggeration := 1.0
var debug_lod_colors := false

var elevation_url := "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
var elevation_encoding := "terrarium"
var imagery_url := "https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/{z}/{y}/{x}"
var imagery_max_zoom := 16
## Deepest zoom the elevation_url source has. Finer tiles are cut out of it.
var elevation_max_zoom := 15
var user_agent := "GodotTerrainStarter/0.1 (+Godot 4; open-data terrain demo)"

var cache_enabled := true
var cache_dir := "user://tile_cache"

var https_proxy := ""
var use_env_proxy := true

## Optional detail elevation (e.g. 1 m 3DEP tiles from scripts/build_dem_tiles.py)
## used inside its bounds from detail_min_zoom down, with elevation_url
## everywhere else and wherever a detail tile is missing.
var detail_url := ""
var detail_min_zoom := 16
var detail_max_zoom := 17
## Deepest mesh zoom inside the detail bounds (finer tiles are cut out of
## detail_max_zoom ones). z19 is about 1 m between vertices at 64 segments.
var detail_mesh_max_zoom := 19
## "west,south,east,north" in degrees. Empty: read from tiles.json beside a
## local detail_url.
var detail_bounds := ""
## Parsed detail bounds in Mercator meters [w, s, e, n], empty when off.
var detail_merc := PackedFloat64Array()

## Optional sharp imagery (e.g. 0.5 m NAIP tiles from scripts/build_naip_tiles.py)
## used inside its bounds from imagery_detail_min_zoom down, with imagery_url
## everywhere else and wherever a tile is missing. Bounds and zooms come from
## tiles.json beside a local url.
var imagery_detail_url := ""
var imagery_detail_min_zoom := 16
var imagery_detail_max_zoom := 18
var imagery_detail_bounds := ""
var imagery_detail_merc := PackedFloat64Array()

## Sun shadows (buildings on the ground, as in Gazebo) out to this distance.
var shadows := true
var shadow_distance_m := 2000.0
## Shadow cascades: 4 (sharpest near the camera), 2 or 1 (cheapest).
var shadow_splits := 4

## Named set of lighter settings applied over the file's values (see PRESETS),
## "" for none. Command-line flags still override it.
var preset := ""
## 3D multisample anti-aliasing: 0 (off), 2, 4 or 8.
var msaa := 2

## Height-map collision for the ground near the camera.
var collision_enabled := true
var collision_radius_m := 600.0
## Physics layer bits of the terrain bodies.
var collision_layer := 1

## Gaussian splats placed on the terrain (GeoSplat specs: path, lat, lon,
## height_m, heading_deg, scale, up, anchor). See docs/godot.md.
var splats: Array = []
## GDGS rendering backend: "" (automatic: Compute on Forward+), "Raster" or "Compute".
var splat_backend := ""

## Only use tiles already in the disk cache (no network).
var offline := false

## swarm-utm viewer feed (see docs/godot.md in swarm-utm).
var swarm_enabled := false
var swarm_url := "ws://127.0.0.1:8765"
var drone_span_m := 6.0
## glTF drawn for each drone (DroneModel): nodes named rotor* or prop* spin. ""
## draws the built-in x500.
var drone_model := "res://models/x500.glb"
## Drone labels shown at most, nearest the camera first (0 = none).
var drone_labels_max := 60
## swarm-utm world folder (or its airspace.json) whose buildings, hubs and
## no-fly volumes are drawn without a live feed. Relative paths start at the
## Godot project folder. A feed that connects replaces it.
var world_path := ""

const _FIELDS := {
	"location": ["location_name:name", "center_lat", "center_lon", "start_altitude_m", "start_offset_south_m"],
	"streaming": ["root_zoom", "max_zoom", "view_radius_m", "lod_factor", "mesh_segments", "max_concurrent_requests",
		"max_loaded_tiles", "unload_after_s", "meshes_per_frame", "update_interval_s"],
	"terrain": ["vertical_exaggeration", "debug_lod_colors"],
	"sources": ["elevation_url", "elevation_encoding", "elevation_max_zoom", "imagery_url", "imagery_max_zoom",
		"user_agent"],
	"detail": ["detail_url:url", "detail_min_zoom:min_zoom", "detail_max_zoom:max_zoom",
		"detail_mesh_max_zoom:mesh_max_zoom", "detail_bounds:bounds"],
	"imagery_detail": ["imagery_detail_url:url", "imagery_detail_min_zoom:min_zoom",
		"imagery_detail_max_zoom:max_zoom", "imagery_detail_bounds:bounds"],
	"lighting": ["shadows", "shadow_distance_m", "shadow_splits"],
	"collision": ["collision_enabled:enabled", "collision_radius_m:radius_m", "collision_layer:layer"],
	"splats": ["splats:items", "splat_backend:backend"],
	"quality": ["preset", "msaa"],
	"cache": ["cache_enabled:enabled", "cache_dir:dir"],
	"network": ["https_proxy", "use_env_proxy"],
	"swarm": ["swarm_enabled:enabled", "swarm_url:url", "drone_span_m", "drone_model", "drone_labels_max",
		"world_path:world"],
}


## Lighter settings for weaker GPUs, applied over terrain_config.cfg by
## [quality] preset or --preset=NAME. "p51": ThinkPad P51 (Quadro M1200, 4 GB
## of video memory, 4-core i7-6820HQ). Untested guesses until a --benchmark on
## the laptop confirms them; see docs/godot.md.
const PRESETS := {
	"p51": {
		"lod_factor": 1.5, # fewer, coarser tiles on screen
		"max_loaded_tiles": 600, # fewer meshes and imagery textures in video memory
		"meshes_per_frame": 2, # smaller hitches while tiles arrive
		"shadow_splits": 1, # one shadow cascade instead of four
		"shadow_distance_m": 800.0,
		"msaa": 0,
		"collision_radius_m": 300.0, # half the colliders
		"splat_backend": "Raster", # lighter than Compute, and GDGS loads each splat whole
		"drone_labels_max": 30, # each label is its own draw call; the drones are one MultiMesh
	},
}


static func load_from(path: String) -> TerrainConfig:
	var cfg := TerrainConfig.new()
	var file := ConfigFile.new()
	var err := file.load(path)
	if err != OK:
		push_warning("TerrainConfig: could not read %s (error %d), using defaults." % [path, err])
		return cfg
	for section: String in _FIELDS:
		for field: String in _FIELDS[section]:
			var prop := field
			var key := field
			if field.contains(":"):
				prop = field.get_slice(":", 0)
				key = field.get_slice(":", 1)
			if file.has_section_key(section, key):
				cfg._set_typed(prop, file.get_value(section, key))
	if not cfg.preset.is_empty():
		cfg.apply_preset(cfg.preset)
	cfg._validate()
	return cfg


## Applies a named preset over the current values. False (and no change) for
## an unknown name.
func apply_preset(name: String) -> bool:
	if not PRESETS.has(name):
		push_warning("TerrainConfig: unknown preset \"%s\" (known: %s)" % [name, ", ".join(PRESETS.keys())])
		preset = ""
		return false
	preset = name
	var values: Dictionary = PRESETS[name]
	for prop: String in values:
		_set_typed(prop, values[prop])
	return true


## Overrides from user arguments, for example: --lat=34.05 --lon=-117.18 --max-zoom=14 --offline --no-imagery
## --imagery-url=... --elevation-url=... --cache-dir=... --lod-factor=... --debug-lod
## --swarm[=ws://host:port] --drone-span=6 --drone-model=path.glb --drone-labels=N --no-detail --detail-url=... --no-collision
## --splat=path@lat,lon[,height_m] (repeatable) --no-splats --no-imagery-detail --imagery-detail-url=...
## --world=path (folder or airspace.json) --no-world --no-shadows
## --preset=p51 (applied first, so the other flags override it) --msaa=0|2|4|8 --shadow-splits=1|2|4
## --splat-backend=Raster|Compute
func apply_cmdline(args: PackedStringArray) -> void:
	for arg in args:
		if arg.begins_with("--preset="):
			apply_preset(arg.trim_prefix("--preset="))
	for arg in args:
		if arg.begins_with("--preset="):
			pass
		elif arg.begins_with("--msaa="):
			msaa = arg.get_slice("=", 1).to_int()
		elif arg.begins_with("--shadow-splits="):
			shadow_splits = arg.get_slice("=", 1).to_int()
		elif arg.begins_with("--splat-backend="):
			splat_backend = arg.trim_prefix("--splat-backend=")
		elif arg == "--no-imagery-detail":
			imagery_detail_url = ""
		elif arg.begins_with("--imagery-detail-url="):
			imagery_detail_url = arg.trim_prefix("--imagery-detail-url=")
			imagery_detail_bounds = ""
		elif arg == "--no-world":
			world_path = ""
		elif arg.begins_with("--world="):
			world_path = arg.trim_prefix("--world=")
		elif arg == "--no-shadows":
			shadows = false
		elif arg == "--no-detail":
			detail_url = ""
		elif arg.begins_with("--detail-url="):
			detail_url = arg.trim_prefix("--detail-url=")
			detail_bounds = ""
		elif arg == "--no-collision":
			collision_enabled = false
		elif arg == "--no-splats":
			splats = []
		elif arg.begins_with("--splat="):
			var spec := GeoSplat.parse_arg(arg.trim_prefix("--splat="))
			if spec.is_empty():
				push_warning("TerrainConfig: --splat=path@lat,lon[,height_m], got %s" % arg)
			else:
				splats.append(spec)
		elif arg == "--offline":
			offline = true
		elif arg == "--no-imagery":
			imagery_url = ""
		elif arg == "--debug-lod":
			debug_lod_colors = true
		elif arg.begins_with("--lat="):
			center_lat = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--lon="):
			center_lon = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--max-zoom="):
			max_zoom = arg.get_slice("=", 1).to_int()
		elif arg.begins_with("--lod-factor="):
			lod_factor = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--imagery-url="):
			imagery_url = arg.trim_prefix("--imagery-url=")
		elif arg.begins_with("--elevation-url="):
			elevation_url = arg.trim_prefix("--elevation-url=")
		elif arg == "--swarm":
			swarm_enabled = true
		elif arg.begins_with("--swarm="):
			swarm_enabled = true
			swarm_url = arg.trim_prefix("--swarm=")
		elif arg.begins_with("--drone-span="):
			drone_span_m = arg.get_slice("=", 1).to_float()
		elif arg.begins_with("--drone-model="):
			drone_model = arg.trim_prefix("--drone-model=")
		elif arg.begins_with("--drone-labels="):
			drone_labels_max = arg.get_slice("=", 1).to_int()
		elif arg.begins_with("--cache-dir="):
			cache_dir = arg.get_slice("=", 1)
	_validate()


func _set_typed(prop: String, value: Variant) -> void:
	var current: Variant = get(prop)
	match typeof(current):
		TYPE_INT:
			set(prop, int(value))
		TYPE_FLOAT:
			set(prop, float(value))
		TYPE_BOOL:
			set(prop, bool(value))
		TYPE_ARRAY:
			if value is Array:
				var items: Array = []
				for item: Variant in value:
					if item is Dictionary and (item as Dictionary).has("path"):
						items.append(item)
				set(prop, items)
		_:
			set(prop, str(value))


func _validate() -> void:
	center_lat = clampf(center_lat, -Geo.MAX_LAT, Geo.MAX_LAT)
	center_lon = wrapf(center_lon, -180.0, 180.0)
	root_zoom = clampi(root_zoom, 0, 20)
	max_zoom = clampi(max_zoom, root_zoom, 22)
	elevation_max_zoom = clampi(elevation_max_zoom, 0, 22)
	detail_min_zoom = clampi(detail_min_zoom, root_zoom, 22)
	detail_max_zoom = clampi(detail_max_zoom, detail_min_zoom, 22)
	detail_mesh_max_zoom = clampi(detail_mesh_max_zoom, detail_max_zoom, 22)
	collision_radius_m = maxf(collision_radius_m, 0.0)
	drone_span_m = maxf(drone_span_m, 0.05)
	drone_labels_max = maxi(drone_labels_max, 0)
	_resolve_detail()
	_resolve_imagery_detail()
	shadow_distance_m = maxf(shadow_distance_m, 10.0)
	mesh_segments = clampi(mesh_segments, 2, 255)
	max_concurrent_requests = clampi(max_concurrent_requests, 1, 32)
	meshes_per_frame = maxi(meshes_per_frame, 1)
	lod_factor = maxf(lod_factor, 0.1)
	max_loaded_tiles = maxi(max_loaded_tiles, 16)
	msaa = 0 if msaa < 2 else (2 if msaa < 4 else (4 if msaa < 8 else 8))
	shadow_splits = 1 if shadow_splits < 2 else (2 if shadow_splits < 4 else 4)
	if splat_backend not in ["", "Raster", "Compute"]:
		push_warning("TerrainConfig: splat backend \"%s\" is not Raster or Compute, using automatic" % splat_backend)
		splat_backend = ""


## Viewport.MSAA_* value for msaa.
func msaa_mode() -> int:
	match msaa:
		2: return Viewport.MSAA_2X
		4: return Viewport.MSAA_4X
		8: return Viewport.MSAA_8X
	return Viewport.MSAA_DISABLED


## DirectionalLight3D shadow mode for shadow_splits.
func shadow_mode() -> int:
	match shadow_splits:
		1: return DirectionalLight3D.SHADOW_ORTHOGONAL
		2: return DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS
	return DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS


func elevation_encoding_id() -> int:
	return TileMeshBuilder.ENCODING_TERRAIN_RGB if elevation_encoding == "terrain_rgb" else TileMeshBuilder.ENCODING_TERRARIUM


## Returns [host, port] for the HTTPS proxy, or [] for none.
func resolve_proxy() -> Array:
	var spec := https_proxy.strip_edges()
	if spec.is_empty() and use_env_proxy:
		spec = OS.get_environment("HTTPS_PROXY")
		if spec.is_empty():
			spec = OS.get_environment("https_proxy")
	if spec.is_empty():
		return []
	spec = spec.trim_prefix("http://").trim_prefix("https://").trim_suffix("/")
	var host := spec
	var port := 8080
	if spec.contains(":"):
		host = spec.get_slice(":", 0)
		port = spec.get_slice(":", 1).to_int()
	return [host, port]


## True for templates read from disk instead of HTTP(S).
static func is_local_url(url: String) -> bool:
	return url.begins_with("res://") or url.begins_with("user://") or url.begins_with("/") \
			or (url.length() > 2 and url[1] == ":" and (url[2] == "/" or url[2] == "\\"))


func has_detail() -> bool:
	return not detail_url.is_empty() and detail_merc.size() == 4


## Parses detail_bounds, or reads bounds and zooms from tiles.json next to a
## local detail_url (written by scripts/build_dem_tiles.py). Leaves the detail
## source off when neither gives bounds.
func _resolve_detail() -> void:
	detail_merc = PackedFloat64Array()
	if detail_url.is_empty():
		return
	var bounds := detail_bounds.strip_edges()
	if bounds.is_empty() and is_local_url(detail_url):
		var meta := read_tiles_json(detail_url)
		if meta.has("bounds"):
			var b: Array = meta["bounds"]
			bounds = ",".join(b.map(func(v: Variant) -> String: return str(v)))
			detail_min_zoom = maxi(int(meta.get("minzoom", detail_min_zoom)), root_zoom)
			detail_max_zoom = maxi(int(meta.get("maxzoom", detail_max_zoom)), detail_min_zoom)
			detail_mesh_max_zoom = maxi(detail_mesh_max_zoom, detail_max_zoom)
	detail_merc = parse_bounds_merc(bounds, "detail")


## Same as _resolve_detail, for the sharp imagery tiles.
func _resolve_imagery_detail() -> void:
	imagery_detail_merc = PackedFloat64Array()
	if imagery_detail_url.is_empty():
		return
	var bounds := imagery_detail_bounds.strip_edges()
	if bounds.is_empty() and is_local_url(imagery_detail_url):
		var meta := read_tiles_json(imagery_detail_url)
		if meta.get("bounds") is Array:
			var b: Array = meta["bounds"]
			bounds = ",".join(b.map(func(v: Variant) -> String: return str(v)))
			if meta.get("minzoom") != null:
				imagery_detail_min_zoom = int(meta["minzoom"])
			if meta.get("maxzoom") != null:
				imagery_detail_max_zoom = int(meta["maxzoom"])
	imagery_detail_min_zoom = clampi(imagery_detail_min_zoom, 0, 22)
	imagery_detail_max_zoom = clampi(imagery_detail_max_zoom, imagery_detail_min_zoom, 22)
	imagery_detail_merc = parse_bounds_merc(bounds, "imagery_detail")


## "west,south,east,north" degrees -> Mercator meters [w, s, e, n], or empty.
static func parse_bounds_merc(bounds: String, what: String) -> PackedFloat64Array:
	var parts := bounds.split(",", false)
	if parts.size() != 4:
		if not bounds.is_empty():
			push_warning("TerrainConfig: %s bounds \"%s\" are not west,south,east,north" % [what, bounds])
		return PackedFloat64Array()
	var w := parts[0].to_float()
	var s := parts[1].to_float()
	var e := parts[2].to_float()
	var n := parts[3].to_float()
	if not (w < e and s < n):
		push_warning("TerrainConfig: bad %s bounds %s" % [what, bounds])
		return PackedFloat64Array()
	return PackedFloat64Array([Geo.lon_to_merc_x(w), Geo.lat_to_merc_y(s), Geo.lon_to_merc_x(e),
			Geo.lat_to_merc_y(n)])


func has_imagery_detail() -> bool:
	return not imagery_detail_url.is_empty() and imagery_detail_merc.size() == 4


## Where a tile's imagery comes from: {layer, key, rect (u0, v0, span)}.
## The sharp tiles inside their bounds from imagery_detail_min_zoom down
## (unless use_base, set after a sharp tile turned out missing), imagery_url
## otherwise. Tiles deeper than the source are cut out of its deepest tile.
func imagery_source(key: int, use_base: bool = false) -> Dictionary:
	var z := Geo.key_z(key)
	var layer := TerrainStreamer.LAYER_IMAGERY
	var src_z := mini(z, imagery_max_zoom)
	if not use_base and has_imagery_detail() and z >= imagery_detail_min_zoom \
			and tile_in_bounds(key, imagery_detail_merc):
		layer = TerrainStreamer.LAYER_IMAGERY_DETAIL
		src_z = mini(z, imagery_detail_max_zoom)
	var win := Geo.ancestor_window(key, src_z)
	return {"layer": layer, "key": win[0], "rect": Vector3(win[1], win[2], win[3])}


## The world's airspace.json as an absolute (or res://) path, or "".
func world_file() -> String:
	var p := world_path.strip_edges()
	if p.is_empty():
		return ""
	if not p.ends_with(".json"):
		p = p.path_join("airspace.json")
	if not is_local_url(p):
		p = ProjectSettings.globalize_path("res://").path_join(p)
	return p.simplify_path()


## tiles.json in the folder above "{z}" of a local tile template, or {}.
static func read_tiles_json(template: String) -> Dictionary:
	var root := template.get_slice("{z}", 0).trim_suffix("/")
	var path := root + "/tiles.json"
	if not FileAccess.file_exists(path):
		return {}
	var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	return parsed if parsed is Dictionary else {}


## True when the tile overlaps the detail bounds (more than touching an edge).
func tile_in_detail(key: int) -> bool:
	return tile_in_bounds(key, detail_merc)


## True when the tile overlaps merc bounds [w, s, e, n] (more than touching an edge).
static func tile_in_bounds(key: int, merc: PackedFloat64Array) -> bool:
	if merc.size() != 4:
		return false
	var z := Geo.key_z(key)
	var w := Geo.tile_west(z, Geo.key_x(key))
	var n := Geo.tile_north(z, Geo.key_y(key))
	var size := Geo.tile_size_merc(z)
	var eps := size * 1e-4 # rounding in tiles.json bounds must not pull in neighbours
	return w + size > merc[0] + eps and w < merc[2] - eps \
			and n > merc[1] + eps and n - size < merc[3] - eps


## Deepest mesh zoom for this tile's area.
func max_zoom_for(key: int) -> int:
	if has_detail() and tile_in_detail(key):
		return maxi(max_zoom, detail_mesh_max_zoom)
	return max_zoom


## Deepest mesh zoom anywhere.
func deepest_zoom() -> int:
	return maxi(max_zoom, detail_mesh_max_zoom) if has_detail() else max_zoom


## Where a tile's elevation comes from: {layer, src_key, u0, v0, span}.
## Detail inside its bounds from detail_min_zoom down (unless use_base, set
## after a detail tile turned out missing), elevation_url otherwise. Tiles
## deeper than their source are cut out of the source's deepest tile.
func elevation_source(key: int, use_base: bool = false) -> Dictionary:
	var z := Geo.key_z(key)
	var layer := TerrainStreamer.LAYER_ELEVATION
	var src_z := mini(z, elevation_max_zoom)
	if not use_base and has_detail() and z >= detail_min_zoom and tile_in_detail(key):
		layer = TerrainStreamer.LAYER_DETAIL
		src_z = mini(z, detail_max_zoom)
	var win := Geo.ancestor_window(key, src_z)
	return {"layer": layer, "src_key": win[0], "u0": win[1], "v0": win[2], "span": win[3]}
