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
var user_agent := "GodotTerrainStarter/0.1 (+Godot 4; open-data terrain demo)"

var cache_enabled := true
var cache_dir := "user://tile_cache"

var https_proxy := ""
var use_env_proxy := true

## Only use tiles already in the disk cache (no network).
var offline := false

## swarm-utm viewer feed (see docs/godot.md in swarm-utm).
var swarm_enabled := false
var swarm_url := "ws://127.0.0.1:8765"
var drone_span_m := 6.0

const _FIELDS := {
	"location": ["location_name:name", "center_lat", "center_lon", "start_altitude_m", "start_offset_south_m"],
	"streaming": ["root_zoom", "max_zoom", "view_radius_m", "lod_factor", "mesh_segments", "max_concurrent_requests",
		"max_loaded_tiles", "unload_after_s", "meshes_per_frame", "update_interval_s"],
	"terrain": ["vertical_exaggeration", "debug_lod_colors"],
	"sources": ["elevation_url", "elevation_encoding", "imagery_url", "imagery_max_zoom", "user_agent"],
	"cache": ["cache_enabled:enabled", "cache_dir:dir"],
	"network": ["https_proxy", "use_env_proxy"],
	"swarm": ["swarm_enabled:enabled", "swarm_url:url", "drone_span_m"],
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
	cfg._validate()
	return cfg


## Overrides from user arguments, for example: --lat=34.05 --lon=-117.18 --max-zoom=14 --offline --no-imagery
## --imagery-url=... --elevation-url=... --cache-dir=... --lod-factor=... --debug-lod
## --swarm[=ws://host:port] --drone-span=6
func apply_cmdline(args: PackedStringArray) -> void:
	for arg in args:
		if arg == "--offline":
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
		_:
			set(prop, str(value))


func _validate() -> void:
	center_lat = clampf(center_lat, -Geo.MAX_LAT, Geo.MAX_LAT)
	center_lon = wrapf(center_lon, -180.0, 180.0)
	root_zoom = clampi(root_zoom, 0, 20)
	max_zoom = clampi(max_zoom, root_zoom, 22)
	mesh_segments = clampi(mesh_segments, 2, 255)
	max_concurrent_requests = clampi(max_concurrent_requests, 1, 32)
	meshes_per_frame = maxi(meshes_per_frame, 1)
	lod_factor = maxf(lod_factor, 0.1)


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
