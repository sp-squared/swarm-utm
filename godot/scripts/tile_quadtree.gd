class_name TileQuadtree
extends RefCounted
## Level-of-detail selection on the slippy-map quadtree.
##
## A tile splits into its 4 children when the camera is closer than
## tile_ground_size * lod_factor (3D distance to the tile's bounding box).
## Each zoom level therefore forms a ring around the camera, and the number of
## tiles stays roughly constant whatever the altitude. Inside the detail
## source's bounds tiles may split deeper (TerrainConfig.max_zoom_for).


## Root tiles (at cfg.root_zoom) within cfg.view_radius_m of the camera.
static func root_tiles(frame: GeoFrame, cam: Vector3, cfg: TerrainConfig) -> Array[int]:
	var z := cfg.root_zoom
	var mx := frame.local_to_merc_x(cam)
	var my := frame.local_to_merc_y(cam)
	var r := cfg.view_radius_m / frame.scale
	var x0 := Geo.merc_to_tile_x(mx - r, z)
	var x1 := Geo.merc_to_tile_x(mx + r, z)
	var y0 := Geo.merc_to_tile_y(my + r, z)
	var y1 := Geo.merc_to_tile_y(my - r, z)
	var out: Array[int] = []
	for y in range(y0, y1 + 1):
		for x in range(x0, x1 + 1):
			out.append(Geo.make_key(z, x, y))
	return out


## Local-space footprint of a tile: Rect2(position = north-west corner, size).
static func tile_rect(frame: GeoFrame, key: int) -> Rect2:
	var o := frame.tile_origin_local(key)
	var s := frame.tile_ground_size(Geo.key_z(key))
	return Rect2(o.x, o.z, s, s)


## 3D distance from the camera to the tile's bounding box. height_range is
## (min, max) elevation in scene units; use (0, 0) when unknown.
static func distance_to_tile(frame: GeoFrame, key: int, cam: Vector3, height_range: Vector2) -> float:
	var r := tile_rect(frame, key)
	var dx := maxf(maxf(r.position.x - cam.x, 0.0), cam.x - r.end.x)
	var dz := maxf(maxf(r.position.y - cam.z, 0.0), cam.z - r.end.y)
	var dy := maxf(maxf(height_range.x - cam.y, 0.0), cam.y - height_range.y)
	return sqrt(dx * dx + dy * dy + dz * dz)


static func should_split(frame: GeoFrame, key: int, distance: float, cfg: TerrainConfig) -> bool:
	var z := Geo.key_z(key)
	return z < cfg.max_zoom_for(key) and distance < frame.tile_ground_size(z) * cfg.lod_factor


## Pure selection (ignores what is loaded): the leaf tiles you would draw with
## everything available. Used by tests and for planning/prefetch.
static func collect_leaves(frame: GeoFrame, cam: Vector3, cfg: TerrainConfig,
		height_range: Vector2 = Vector2.ZERO) -> Array[int]:
	var out: Array[int] = []
	var stack: Array[int] = root_tiles(frame, cam, cfg)
	while not stack.is_empty():
		var key: int = stack.pop_back()
		var d := distance_to_tile(frame, key, cam, height_range)
		if should_split(frame, key, d, cfg):
			stack.append_array(Geo.child_keys(key))
		else:
			out.append(key)
	return out
