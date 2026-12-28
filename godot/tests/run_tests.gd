extends SceneTree
## Offline unit tests (no network). Run:
##   godot --headless --path . -s res://tests/run_tests.gd

var _passed := 0
var _failed := 0


func _initialize() -> void:
	print("Running Godot Terrain Starter tests")
	_test_mercator_round_trip()
	_test_tile_math()
	_test_keys()
	_test_terrarium_decode()
	_test_terrain_rgb_decode()
	_test_mesh_flat()
	_test_mesh_slope_and_winding()
	_test_grid_sampling()
	_test_image_decoding()
	_test_quadtree_selection()
	_test_cache_round_trip()
	_test_config()
	_test_swarm_frames()
	_test_swarm_layers()
	print("Tests: %d passed, %d failed" % [_passed, _failed])
	quit(1 if _failed > 0 else 0)


func check(cond: bool, what: String) -> void:
	if cond:
		_passed += 1
	else:
		_failed += 1
		printerr("FAIL: " + what)


func _test_mercator_round_trip() -> void:
	for ll in [[-117.1825, 34.0556], [0.0, 0.0], [151.2, -33.87], [-179.9, 80.0]]:
		var mx := Geo.lon_to_merc_x(ll[0])
		var my := Geo.lat_to_merc_y(ll[1])
		check(absf(Geo.merc_x_to_lon(mx) - ll[0]) < 1e-9, "lon round trip %s" % str(ll))
		check(absf(Geo.merc_y_to_lat(my) - ll[1]) < 1e-9, "lat round trip %s" % str(ll))
	var frame := GeoFrame.new(34.0556, -117.1825)
	var p := frame.lonlat_to_local(-117.1825, 34.0556)
	check(p.length() < 0.01, "center maps to local origin")
	var north := frame.lonlat_to_local(-117.1825, 34.0556 + 0.01)
	check(north.z < 0.0 and absf(north.x) < 0.01, "north is -Z")
	# 0.01 degrees of latitude is about 1109 m on the ground.
	check(absf(-north.z - 1109.0) < 15.0, "local scale is ground meters (%f)" % -north.z)
	var east := frame.lonlat_to_local(-117.1825 + 0.01, 34.0556)
	check(east.x > 0.0, "east is +X")
	# 0.01 degrees of longitude at 34.06 N is about 922 m.
	check(absf(east.x - 922.0) < 10.0, "east scale (%f)" % east.x)


func _test_tile_math() -> void:
	var mx := Geo.lon_to_merc_x(-117.1825)
	var my := Geo.lat_to_merc_y(34.0556)
	# Downtown Redlands. Same result as the standard slippy-map formula.
	check(Geo.merc_to_tile_x(mx, 15) == 5717 and Geo.merc_to_tile_y(my, 15) == 13083,
			"Redlands z15 tile is 5717/13083 (got %d/%d)" % [Geo.merc_to_tile_x(mx, 15), Geo.merc_to_tile_y(my, 15)])
	check(Geo.merc_to_tile_x(mx, 12) == 714 and Geo.merc_to_tile_y(my, 12) == 1635, "Redlands z12 tile")
	var key := Geo.make_key(15, 5717, 13083)
	check(Geo.tile_west(15, 5717) <= mx and mx < Geo.tile_west(15, 5718), "tile west/east bounds")
	check(Geo.tile_north(15, 13083) >= my and my > Geo.tile_north(15, 13084), "tile north/south bounds")
	var frame := GeoFrame.new(34.0556, -117.1825)
	check(absf(frame.tile_ground_size(15) - 1013.2) < 2.0, "z15 tile is about 1013 m here (%f)" % frame.tile_ground_size(15))
	var o := frame.tile_origin_local(key)
	check(o.x <= 0.0 and o.z <= 0.0 and o.x > -1014.0 and o.z > -1014.0, "tile origin is the NW corner of the center tile")


func _test_keys() -> void:
	var key := Geo.make_key(15, 5717, 13083)
	check(Geo.key_z(key) == 15 and Geo.key_x(key) == 5717 and Geo.key_y(key) == 13083, "key pack/unpack")
	check(Geo.key_to_string(key) == "15/5717/13083", "key string")
	var parent := Geo.parent_key(key)
	check(parent == Geo.make_key(14, 2858, 6541), "parent key")
	var kids := Geo.child_keys(parent)
	check(kids.size() == 4 and kids.has(key), "children include original")
	check(Geo.is_ancestor_or_self(parent, key) and not Geo.is_ancestor_or_self(key, parent), "ancestor test")
	check(Geo.format_url("https://h/{z}/{x}/{y}.png", key) == "https://h/15/5717/13083.png", "url template")
	check(Geo.format_url("https://h/tile/{z}/{y}/{x}", key) == "https://h/tile/15/13083/5717", "url template y/x order")


func _test_terrarium_decode() -> void:
	for h in [-432.5, 0.0, 412.25, 3505.75, 8848.0]:
		var c := TileMeshBuilder.encode_terrarium(h)
		var back := TileMeshBuilder.decode_height(c[0], c[1], c[2], TileMeshBuilder.ENCODING_TERRARIUM)
		check(absf(back - h) < 1.0 / 256.0 + 1e-6, "terrarium round trip %f -> %f" % [h, back])
	check(TileMeshBuilder.decode_height(128, 0, 0, TileMeshBuilder.ENCODING_TERRARIUM) == 0.0, "terrarium sea level")


func _test_terrain_rgb_decode() -> void:
	# 0 m: (0 + 10000) / 0.1 = 100000 = 1*65536 + 134*256 + 160
	check(absf(TileMeshBuilder.decode_height(1, 134, 160, TileMeshBuilder.ENCODING_TERRAIN_RGB)) < 1e-6, "terrain-rgb sea level")


func _make_tile(height_fn: Callable, size: int = 256) -> Image:
	var data := PackedByteArray()
	data.resize(size * size * 3)
	for y in size:
		for x in size:
			var c := TileMeshBuilder.encode_terrarium(height_fn.call(x, y))
			var o := (y * size + x) * 3
			data[o] = c[0]
			data[o + 1] = c[1]
			data[o + 2] = c[2]
	return Image.create_from_data(size, size, false, Image.FORMAT_RGB8, data)


func _test_mesh_flat() -> void:
	var img := _make_tile(func(_x: int, _y: int) -> float: return 100.0)
	var r := TileMeshBuilder.build_from_image(img, TileMeshBuilder.ENCODING_TERRARIUM, 16, 1000.0, 2.0)
	var n: int = r["n"]
	var verts: PackedVector3Array = r["vertices"]
	check(n == 17, "grid size")
	check(verts.size() == 17 * 17 + 4 * 17, "vertex count includes skirts (%d)" % verts.size())
	check((r["indices"] as PackedInt32Array).size() == 16 * 16 * 6 + 4 * 16 * 6, "index count")
	check(absf(r["h_min"] - 100.0) < 0.01 and absf(r["h_max"] - 100.0) < 0.01, "flat height range")
	check(absf(verts[0].y - 200.0) < 0.05, "exaggeration applied")
	check(verts[16].x > 999.0 and verts[16 * 17].z > 999.0, "grid spans tile size, +X east, +Z south")
	check((r["normals"] as PackedVector3Array)[100].is_equal_approx(Vector3.UP), "flat normal is up")
	check(verts[17 * 17].y < verts[0].y - 4.0, "skirt hangs below edge")
	var mesh := TileMeshBuilder.to_array_mesh(r)
	check(mesh.get_surface_count() == 1, "array mesh created")


func _test_mesh_slope_and_winding() -> void:
	# Rises 1 m per pixel to the east: 256 m over the tile.
	var img := _make_tile(func(x: int, _y: int) -> float: return float(x))
	var r := TileMeshBuilder.build_from_image(img, TileMeshBuilder.ENCODING_TERRARIUM, 16, 256.0, 1.0)
	var normals: PackedVector3Array = r["normals"]
	var nrm := normals[8 * 17 + 8]
	check(nrm.x < -0.5 and absf(nrm.z) < 0.01, "east-rising slope normal points west (%s)" % str(nrm))
	var verts: PackedVector3Array = r["vertices"]
	var idx: PackedInt32Array = r["indices"]
	# Godot treats clockwise triangles as front faces; Plane(a, b, c) points out of the front.
	var plane := Plane(verts[idx[0]], verts[idx[1]], verts[idx[2]])
	check(plane.normal.y > 0.0, "first triangle faces up (%s)" % str(plane.normal))


func _test_grid_sampling() -> void:
	var img := _make_tile(func(x: int, y: int) -> float: return float(x) + 2.0 * float(y))
	var r := TileMeshBuilder.build_from_image(img, TileMeshBuilder.ENCODING_TERRARIUM, 32, 1000.0, 1.0)
	var mid := TileMeshBuilder.sample_grid(r["heights"], r["n"], 0.5, 0.5)
	check(absf(mid - (127.5 + 255.0)) < 1.0, "grid sample at center (%f)" % mid)


func _test_image_decoding() -> void:
	var img := _make_tile(func(_x: int, _y: int) -> float: return 50.0, 64)
	var png := img.save_png_to_buffer()
	var back := TileMeshBuilder.decode_image(png)
	check(back != null and back.get_width() == 64, "PNG decode")
	var jpg := img.save_jpg_to_buffer(0.9)
	check(TileMeshBuilder.decode_image(jpg) != null, "JPEG decode (imagery path)")
	check(TileMeshBuilder.decode_image(PackedByteArray([1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])) == null, "garbage rejected")


func _test_quadtree_selection() -> void:
	var cfg := TerrainConfig.new()
	var frame := GeoFrame.new(cfg.center_lat, cfg.center_lon)
	var low := TileQuadtree.collect_leaves(frame, Vector3(0, 450, 0), cfg, Vector2(300, 500))
	var high := TileQuadtree.collect_leaves(frame, Vector3(0, 9000, 0), cfg, Vector2(300, 500))
	var max_z_low := 0
	for k in low:
		max_z_low = maxi(max_z_low, Geo.key_z(k))
	var max_z_high := 0
	for k in high:
		max_z_high = maxi(max_z_high, Geo.key_z(k))
	check(max_z_low == cfg.max_zoom, "finest zoom under a low camera")
	check(max_z_high < cfg.max_zoom, "coarser zoom from 9 km up (max z%d)" % max_z_high)
	check(low.size() > high.size(), "more tiles near the ground (%d vs %d)" % [low.size(), high.size()])
	check(low.size() < 400, "tile count stays bounded (%d)" % low.size())
	# Leaves never overlap.
	var overlap := false
	var seen := {}
	for k in low:
		seen[k] = true
	for k in low:
		var p := Geo.parent_key(k)
		while p >= 0 and Geo.key_z(p) >= cfg.root_zoom:
			if seen.has(p):
				overlap = true
			p = Geo.parent_key(p)
	check(not overlap, "no leaf is inside another leaf")
	# The tile under the camera is the finest one.
	var center_key := Geo.make_key(15, 5717, 13083)
	check(low.has(center_key), "center tile selected at z15")
	print("  quadtree: %d leaves at 450 m, %d leaves at 9 km" % [low.size(), high.size()])


func _test_cache_round_trip() -> void:
	var dir := "user://test_cache_%d" % Time.get_ticks_usec()
	var cache := TileCache.new(dir, true)
	var key := Geo.make_key(15, 1, 2)
	var data := PackedByteArray([9, 8, 7, 6])
	check(not cache.has("elevation", key), "cache miss first")
	check(cache.write("elevation", key, data), "cache write")
	check(cache.has("elevation", key) and cache.read("elevation", key) == data, "cache read back")
	check(cache.stats()["files"] == 1, "cache stats")
	cache.clear()
	check(not cache.has("elevation", key), "cache cleared")
	DirAccess.remove_absolute(dir)


func _test_config() -> void:
	var cfg := TerrainConfig.load_from("res://terrain_config.cfg")
	check(absf(cfg.center_lat - 34.0556) < 1e-6 and absf(cfg.center_lon + 117.1825) < 1e-6, "config center")
	check(cfg.max_zoom == 15 and cfg.mesh_segments == 64, "config streaming values")
	cfg.apply_cmdline(PackedStringArray(["--lat=40.0", "--lon=-105.0", "--offline", "--no-imagery", "--max-zoom=13"]))
	check(cfg.center_lat == 40.0 and cfg.center_lon == -105.0 and cfg.offline and cfg.imagery_url == "" and cfg.max_zoom == 13,
			"command-line overrides")
	cfg.https_proxy = "http://proxy.example:3128"
	check(cfg.resolve_proxy() == ["proxy.example", 3128], "proxy parsing")


func _test_swarm_frames() -> void:
	# Without terrain the ground falls back to 0: sim (x east, y north, z up) -> Godot (x, z, -y).
	var view := SwarmView.new()
	check(view.sim_to_local(10.0, 20.0, 30.0).is_equal_approx(Vector3(10.0, 30.0, -20.0)), "sim to Godot axes")
	# Yaw is a math angle (east = 0, counter-clockwise); the drone model's nose is +X.
	var nose := Quaternion(Vector3.UP, PI / 2.0) * Vector3.RIGHT
	check(nose.is_equal_approx(Vector3(0.0, 0.0, -1.0)), "yaw 90 degrees points north (%s)" % str(nose))
	view.free()
	var cfg := TerrainConfig.new()
	cfg.apply_cmdline(PackedStringArray(["--swarm=ws://10.0.0.5:9000", "--drone-span=0.75"]))
	check(cfg.swarm_enabled and cfg.swarm_url == "ws://10.0.0.5:9000" and cfg.drone_span_m == 0.75, "swarm options")


func _test_swarm_layers() -> void:
	# The page's ramp: hsl(0, 0.9, 0.5) is red, and the light end is lighter than the dark end.
	var red := SwarmLayers.hsl(0.0, 1.0, 0.5)
	check(red.is_equal_approx(Color(1, 0, 0)), "hsl red (%s)" % str(red))
	check(SwarmLayers.seq_color(0.74, 0.0, 10.0, 1.0).get_luminance() > SwarmLayers.seq_color(0.74, 10.0, 10.0, 1.0).get_luminance(),
			"ramp gets darker with the value")
	# A 10 x 20 m footprint from 0 to 12 m: 4 walls (6 vertices each) and a 2-triangle roof.
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	check(SwarmLayers.add_prism(st, [[0, 0], [10, 0], [10, 20], [0, 20]], 0.0, 12.0, Color.GRAY), "prism built")
	var arrays := st.commit_to_arrays()
	var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX]
	check(verts.size() == 4 * 6 + 6, "prism vertex count (%d)" % verts.size())
	var top := -INF
	var min_z := INF
	for v in verts:
		top = maxf(top, v.y)
		min_z = minf(min_z, v.z)
	check(top == 12.0 and min_z == -20.0, "prism height and north is -Z")
	check(not SwarmLayers.add_prism(st, [[0, 0], [1, 1]], 0.0, 1.0, Color.GRAY), "degenerate footprint skipped")
