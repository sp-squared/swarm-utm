class_name GeoSplat
extends Node3D
## A Gaussian splat (GDGS plugin, addons/gdgs) placed at a lat/lon on the
## streamed terrain.
##
## Spec keys (terrain_config.cfg [splats] items, or --splat=path@lat,lon[,height]):
##   path        res:// file imported by GDGS (fast), or any .ply / .compressed.ply /
##               .splat / .sog / .glb path, decoded at startup (slow for big files)
##   lat, lon    where the splat's anchor goes (degrees)
##   height_m    extra height above the ground there (default 0)
##   heading_deg turn about the vertical, clockwise seen from above (default 0)
##   scale       uniform scale (default 1)
##   up          "y" for y-up files (Godot, Blender exports, most web viewers)
##               or "colmap" for raw y-down captures (GDGS's own default turn)
##   anchor      "bottom": the splat's lowest point sits on the ground (default)
##               "center": its centre (GDGS centres splats on their mean point)
##
## The ground is re-read twice a second, so the splat settles as finer tiles
## load and follows a recentred terrain (swarm hello).

const BinaryPlyReader = preload("res://addons/gdgs/importers/parsers/binary_ply_reader.gd")
const StandardPlyDecoder = preload("res://addons/gdgs/importers/decoders/standard_ply_decoder.gd")
const CompressedPlyDecoder = preload("res://addons/gdgs/importers/decoders/compressed_ply_decoder.gd")
const SplatDecoder = preload("res://addons/gdgs/importers/decoders/splat_decoder.gd")
const SogDecoder = preload("res://addons/gdgs/importers/decoders/sog_decoder.gd")
const GltfDecoder = preload("res://addons/gdgs/importers/decoders/gltf_decoder.gd")
const GaussianResourceBuilder = preload("res://addons/gdgs/importers/builders/gaussian_resource_builder.gd")

const REPLACE_EVERY_S := 0.5

var spec: Dictionary = {}
var streamer: TerrainStreamer
var resource: GaussianResource
var splat: GaussianSplatNode
var load_ms := 0.0
var error := ""
## Ground height under the anchor last used (NaN until the terrain is there).
var ground := NAN
var _model := Transform3D.IDENTITY
var _timer := 0.0


## Parses "path@lat,lon[,height_m]" (the --splat= argument) into a spec, or {}.
static func parse_arg(text: String) -> Dictionary:
	var at := text.rfind("@")
	if at <= 0:
		return {}
	var parts := text.substr(at + 1).split(",", false)
	if parts.size() < 2:
		return {}
	var out := {"path": text.substr(0, at), "lat": parts[0].to_float(), "lon": parts[1].to_float()}
	if parts.size() > 2:
		out["height_m"] = parts[2].to_float()
	return out


## Loads a splat file: an imported res:// resource when there is one, else
## the GDGS decoders at runtime. {ok, resource, ms, message}.
static func load_resource(path: String) -> Dictionary:
	var t0 := Time.get_ticks_msec()
	if path.begins_with("res://") and ResourceLoader.exists(path):
		var res: Resource = load(path)
		if res is GaussianResource:
			return {"ok": true, "resource": res, "ms": Time.get_ticks_msec() - t0}
	if not FileAccess.file_exists(path):
		return {"ok": false, "message": "no such file: " + path}
	var lower := path.to_lower()
	var dec := {}
	if lower.ends_with(".compressed.ply"):
		dec = CompressedPlyDecoder.decode(path)
	elif lower.ends_with(".ply"):
		var header := BinaryPlyReader.read(path, false)
		var vertex := BinaryPlyReader.get_element(header, "vertex") if header.get("ok", false) else {}
		var props: Dictionary = vertex.get("property_map", {})
		dec = CompressedPlyDecoder.decode(path) if props.has("packed_position") else StandardPlyDecoder.decode(path)
	elif lower.ends_with(".splat"):
		dec = SplatDecoder.decode(path)
	elif lower.ends_with(".sog"):
		dec = SogDecoder.decode(path)
	elif lower.ends_with(".glb") or lower.ends_with(".gltf"):
		dec = GltfDecoder.decode(path)
	else:
		return {"ok": false, "message": "unsupported splat format: " + path.get_extension()}
	if not dec.get("ok", false):
		return {"ok": false, "message": str(dec.get("message", "decode failed"))}
	var built := GaussianResourceBuilder.build(dec["canonical"])
	if not built.get("ok", false):
		return {"ok": false, "message": str(built.get("message", "build failed"))}
	return {"ok": true, "resource": built["resource"], "ms": Time.get_ticks_msec() - t0}


## The splat node's transform under the anchor: turn, scale, the y-down
## correction for "colmap" files, and the lift that stands the box's lowest
## corner on y = 0 for anchor "bottom".
static func model_transform(aabb: AABB, up: String, heading_deg: float, scale_factor: float,
		anchor: String) -> Transform3D:
	var basis := Basis(Vector3.UP, -deg_to_rad(heading_deg)).scaled(Vector3.ONE * scale_factor)
	if up == "colmap":
		basis = basis * GaussianSplatNode.get_model_orientation_correction().basis
	var lift := 0.0
	if anchor != "center" and aabb.size != Vector3.ZERO:
		var min_y := INF
		for i in 8:
			min_y = minf(min_y, (basis * aabb.get_endpoint(i)).y)
		lift = -min_y
	return Transform3D(basis, Vector3(0.0, lift, 0.0))


func _ready() -> void:
	var path := str(spec.get("path", ""))
	var r := load_resource(path)
	if not r.get("ok", false):
		error = str(r.get("message", "?"))
		push_warning("Splat %s: %s" % [path, error])
		return
	resource = r["resource"]
	load_ms = float(r["ms"])
	_model = model_transform(resource.aabb, str(spec.get("up", "y")), float(spec.get("heading_deg", 0.0)),
			float(spec.get("scale", 1.0)), str(spec.get("anchor", "bottom")))
	print("Splat %s: %d gaussians, loaded in %.0f ms" % [path.get_file(), resource.point_count, load_ms])


func _process(delta: float) -> void:
	_timer -= delta
	if resource == null or streamer == null or streamer.frame == null or _timer > 0.0:
		return
	_timer = REPLACE_EVERY_S
	place_now()


## Re-reads the ground under the anchor and moves the splat there. Creates the
## splat node the first time the ground is known, so it never shows floating.
func place_now() -> bool:
	if resource == null or streamer == null:
		return false
	var p := streamer.frame.lonlat_to_local(float(spec.get("lon", 0.0)), float(spec.get("lat", 0.0)))
	var g := streamer.get_height_at(p)
	if is_nan(g):
		return false
	ground = g
	position = Vector3(p.x, g + float(spec.get("height_m", 0.0)), p.z)
	if splat == null:
		splat = GaussianSplatNode.new()
		splat.name = "Splat"
		splat.gaussian = resource
		add_child(splat)
		# Set after entering the tree: GDGS turns an identity-transform node
		# 180 degrees about Z on enter, which model_transform already decides.
		splat.transform = _model
	return true


func point_count() -> int:
	return resource.point_count if resource != null else 0
