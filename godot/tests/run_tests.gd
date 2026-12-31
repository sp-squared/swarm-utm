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
	_test_quality_preset()
	_test_swarm_frames()
	_test_drone_model()
	_test_drone_motion()
	_test_fleet_packing()
	_test_swarm_bench()
	_test_swarm_layers()
	_test_ancestor_window()
	_test_mesh_subrect()
	_test_detail_config()
	_test_splat_spec()
	_test_imagery_detail_config()
	_test_world_messages()
	_test_timeline()
	_test_event_list()
	_test_recorder_math()
	_run_async_tests()


## Tests that need frames (fetcher, physics) run after the synchronous ones.
func _run_async_tests() -> void:
	await _test_collision_shape()
	_test_splat_runtime_load()
	await _test_streamer_detail_and_collision()
	_test_world_file_load()
	await _test_orbit_math()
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


func _test_quality_preset() -> void:
	var cfg := TerrainConfig.load_from("res://terrain_config.cfg")
	check(cfg.preset == "" and cfg.msaa == 2 and cfg.shadow_splits == 4 and cfg.splat_backend == ""
			and is_equal_approx(cfg.lod_factor, 2.0) and is_equal_approx(cfg.collision_radius_m, 600.0),
			"shipped config has no preset")
	check(cfg.msaa_mode() == Viewport.MSAA_2X and cfg.shadow_mode() == DirectionalLight3D.SHADOW_PARALLEL_4_SPLITS,
			"default MSAA 2x and four shadow cascades")
	check(cfg.apply_preset("p51"), "p51 preset exists")
	cfg._validate()
	check(cfg.preset == "p51" and is_equal_approx(cfg.lod_factor, 1.5) and cfg.max_loaded_tiles == 600
			and cfg.meshes_per_frame == 2 and cfg.msaa == 0 and cfg.shadow_splits == 1
			and is_equal_approx(cfg.shadow_distance_m, 800.0) and is_equal_approx(cfg.collision_radius_m, 300.0)
			and cfg.splat_backend == "Raster" and cfg.drone_labels_max == 30, "p51 preset values")
	check(cfg.msaa_mode() == Viewport.MSAA_DISABLED and cfg.shadow_mode() == DirectionalLight3D.SHADOW_ORTHOGONAL,
			"p51: MSAA off, one shadow cascade")
	check(cfg.shadows and cfg.collision_enabled and cfg.mesh_segments == 64,
			"p51 keeps shadows, collision and mesh detail on")
	# Command-line flags override the preset wherever they stand.
	var c2 := TerrainConfig.load_from("res://terrain_config.cfg")
	c2.apply_cmdline(PackedStringArray(["--lod-factor=2.5", "--preset=p51", "--msaa=4", "--no-shadows"]))
	check(c2.preset == "p51" and is_equal_approx(c2.lod_factor, 2.5) and c2.msaa == 4 and not c2.shadows
			and c2.shadow_splits == 1, "flags override the preset")
	# An unknown name changes nothing.
	var c3 := TerrainConfig.load_from("res://terrain_config.cfg")
	check(not c3.apply_preset("p99") and c3.preset == "" and is_equal_approx(c3.lod_factor, 2.0), "unknown preset ignored")
	# Odd values snap to the nearest supported ones.
	c3.apply_cmdline(PackedStringArray(["--msaa=3", "--shadow-splits=3", "--splat-backend=Fast"]))
	check(c3.msaa == 2 and c3.shadow_splits == 2 and c3.splat_backend == ""
			and c3.shadow_mode() == DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS, "quality values snap")
	# A preset in the file wins over the file's own lines.
	var path := "user://test_preset.cfg"
	var file := ConfigFile.new()
	file.set_value("quality", "preset", "p51")
	file.set_value("streaming", "lod_factor", 3.0)
	file.set_value("collision", "radius_m", 900.0)
	file.save(path)
	var c4 := TerrainConfig.load_from(path)
	check(c4.preset == "p51" and is_equal_approx(c4.lod_factor, 1.5) and is_equal_approx(c4.collision_radius_m, 300.0),
			"preset in the file applies over its values")
	DirAccess.remove_absolute(ProjectSettings.globalize_path(path))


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
	var shipped := TerrainConfig.load_from("res://terrain_config.cfg")
	check(shipped.drone_model == "res://models/x500.glb" and shipped.drone_labels_max == 60, "shipped drone model and labels")
	cfg.apply_cmdline(PackedStringArray(["--drone-model=/tmp/my.glb", "--drone-labels=-3"]))
	check(cfg.drone_model == "/tmp/my.glb" and cfg.drone_labels_max == 0, "drone model and label flags")


func _test_drone_model() -> void:
	# The built-in x500: real size, four props, five surfaces (body, frame, nose, prop discs, blades).
	var built := DroneModel.load_model("")
	var mesh: ArrayMesh = built["mesh"]
	check(absf(float(built["span"]) - DroneModel.SPAN_M) < 0.01, "x500 span is 0.75 m (%f)" % float(built["span"]))
	check(int(built["rotors"]) == 4 and mesh.get_surface_count() == 5, "x500: 4 rotors, 5 surfaces (%d, %d)" % [
			int(built["rotors"]), mesh.get_surface_count()])
	var tinted := 0
	var spinning := 0
	for i in mesh.get_surface_count():
		var m := mesh.surface_get_material(i)
		if m is ShaderMaterial:
			spinning += 1
			check(mesh.surface_get_format(i) & Mesh.ARRAY_FORMAT_CUSTOM0 != 0, "spinning surface carries its hub")
		elif (m as StandardMaterial3D).vertex_color_use_as_albedo:
			tinted += 1
	check(tinted == 1 and spinning == 2, "only the body takes the status colour; discs and blades spin")
	var aabb := mesh.get_aabb()
	check(absf(aabb.position.y) < 1e-4 and aabb.end.y > 0.25 and aabb.end.y < 0.35, "skids on y = 0, about 0.3 m tall")
	# Each prop turns about its own motor: hubs at the arm ends, front right counter-clockwise.
	var arrays := mesh.surface_get_arrays(4)
	var custom: PackedFloat32Array = arrays[Mesh.ARRAY_CUSTOM0]
	var hubs := {}
	for k in range(0, custom.size(), 4):
		hubs[Vector3(snappedf(custom[k], 0.001), snappedf(custom[k + 1], 0.001), snappedf(custom[k + 2], 0.001))] = custom[k + 3]
	var arm := DroneModel.WHEELBASE_M * 0.5 * sqrt(0.5)
	var fr := Vector3(snappedf(arm, 0.001), DroneModel.ROTOR_Y, snappedf(arm, 0.001))
	check(hubs.size() == 4 and hubs.get(fr, 0.0) == 1.0, "four hubs, front right turns counter-clockwise (%s)" % str(hubs))
	check(DroneModel.spin_direction("rotor_1", Vector3(0.18, 0.2, -0.18)) == -1.0
			and DroneModel.spin_direction("rotor_2", Vector3(-0.18, 0.2, -0.18)) == 1.0
			and DroneModel.spin_direction("Prop_front_CW", Vector3(1, 0, 1)) == -1.0
			and DroneModel.spin_direction("prop_ccw", Vector3(1, 0, -1)) == 1.0, "spin directions")
	# The shipped glTF is the same model (written by tools/export_x500.gd).
	var glb := DroneModel.load_model(DroneModel.DEFAULT_PATH)
	check(str(glb["source"]) == DroneModel.DEFAULT_PATH and int(glb["rotors"]) == 4
			and absf(float(glb["span"]) - float(built["span"])) < 1e-3
			and (glb["mesh"] as ArrayMesh).get_surface_count() == 5, "shipped x500.glb loads (%s)" % str(glb["source"]))
	check(str(DroneModel.load_model("res://models/missing.glb")["source"]) == "built-in x500", "missing model falls back")
	# Another model: a prop node named *_cw, a body material, and a mesh nested in a scaled node.
	var root := Node3D.new()
	var hull := MeshInstance3D.new()
	var box := BoxMesh.new()
	var body_mat := StandardMaterial3D.new()
	body_mat.resource_name = "Body paint"
	box.material = body_mat
	hull.mesh = box
	root.add_child(hull)
	var trim := MeshInstance3D.new()
	trim.mesh = BoxMesh.new()
	trim.position = Vector3(0.0, 0.6, 0.0)
	root.add_child(trim)
	var prop := Node3D.new()
	prop.name = "Prop_A_cw"
	prop.position = Vector3(2.0, 0.5, 0.0)
	prop.scale = Vector3(2.0, 2.0, 2.0)
	var blade := MeshInstance3D.new()
	blade.mesh = BoxMesh.new()
	prop.add_child(blade)
	root.add_child(prop)
	var merged := DroneModel.merge(root)
	root.free()
	var mm: ArrayMesh = merged["mesh"]
	check(int(merged["rotors"]) == 1 and mm.get_surface_count() == 3, "custom model: 1 rotor, 3 surfaces")
	check(absf(float(merged["span"]) - 2.0 * Vector2(3.0, 1.0).length()) < 1e-3, "span from the farthest vertex (%f)" % float(merged["span"]))
	var tints := 0
	for i in mm.get_surface_count():
		var m := mm.surface_get_material(i)
		if m is StandardMaterial3D and (m as StandardMaterial3D).vertex_color_use_as_albedo:
			tints += 1
		if m is ShaderMaterial:
			var c: PackedFloat32Array = mm.surface_get_arrays(i)[Mesh.ARRAY_CUSTOM0]
			check(Vector4(c[0], c[1], c[2], c[3]).is_equal_approx(Vector4(2.0, 0.5, 0.0, -1.0)), "custom hub and _cw direction")
			var v: PackedVector3Array = mm.surface_get_arrays(i)[Mesh.ARRAY_VERTEX]
			var hi := -INF
			for p in v:
				hi = maxf(hi, p.x)
			check(is_equal_approx(hi, 3.0), "prop mesh scaled and moved into the model frame (%f)" % hi)
	check(tints == 1, "only the body* material is tinted when the model has one")


func _test_drone_motion() -> void:
	# Lean: sim (east, north, up) to Godot (x, y, -z), level when missing, at most 60 degrees.
	check(SwarmView.lean_from_sim(Vector3.INF) == Vector3.UP and SwarmView.lean_from_sim(Vector3.ZERO) == Vector3.UP,
			"no lean is level")
	check(SwarmView.lean_from_sim(Vector3(1.0, 0.0, 1.0)).is_equal_approx(Vector3(sqrt(0.5), sqrt(0.5), 0.0)),
			"east lean tilts toward +X")
	check(SwarmView.lean_from_sim(Vector3(0.0, 1.0, 1.0)).z < -0.5, "north lean tilts toward -Z")
	check(is_equal_approx(SwarmView.lean_from_sim(Vector3(10.0, 0.0, 0.5)).angle_to(Vector3.UP), deg_to_rad(60.0)),
			"tilt capped at 60 degrees")
	# Acceleration from velocity (Tier A): 2 m/s^2 east, frames every 0.2 s.
	var d := SwarmView.Drone.new()
	for i in 20:
		SwarmView.update_motion(d, Vector3(2.0 * 0.2 * i, 0.0, 0.0), 0.2 * i, false)
	check(absf(d.acc.x - 2.0) < 0.05 and absf(d.acc.y) < 1e-6, "filtered acceleration (%s)" % str(d.acc))
	# Seeking back starts over.
	SwarmView.update_motion(d, Vector3(1.0, 0.0, 0.0), 1.0, false)
	check(d.acc == Vector3.ZERO, "seek back resets the acceleration")
	# Parked: still near a pad's height for PARK_AFTER_S; moving starts the count again.
	var p := SwarmView.Drone.new()
	for i in 20:
		SwarmView.update_motion(p, Vector3.ZERO, 0.2 * i, true)
	check(p.still_s >= SwarmView.PARK_AFTER_S, "still on a pad counts as parked")
	SwarmView.update_motion(p, Vector3(0.0, 0.0, 1.0), 4.2, true)
	check(p.still_s == 0.0, "climbing is not parked")
	var h := SwarmView.Drone.new()
	for i in 30:
		SwarmView.update_motion(h, Vector3.ZERO, 0.2 * i, false)
	check(h.still_s == 0.0, "hovering away from pads keeps the rotors turning")
	# Through the frame handler: a Tier A drone speeding up eastward leans east; a PX4 lean wins.
	var view := SwarmView.new()
	for i in 10:
		view._on_frame({"t": 0.2 * i, "veh": [
				{"id": 1, "p": [0.4 * i * i * 0.1, 0.0, 30.0], "v": [2.0 * 0.2 * i, 0.0, 0.0], "yaw": 0.0, "ok": true},
				{"id": 2, "p": [0.0, 0.0, 30.0], "v": [2.0 * 0.2 * i, 0.0, 0.0], "yaw": 0.0, "ok": false,
						"lean": [0.0, 1.0, 1.0]}]})
	var d1: SwarmView.Drone = view._drones[1]
	var d2: SwarmView.Drone = view._drones[2]
	check(d1.lean.x > 0.1 and absf(d1.lean.z) < 1e-6, "Tier A drone leans into its acceleration (%s)" % str(d1.lean))
	check(d2.lean.z < -0.5 and absf(d2.lean.x) < 1e-6 and not d2.ok, "the frame's lean wins (%s)" % str(d2.lean))
	for id: int in view._drones:
		(view._drones[id] as SwarmView.Drone).node.free()
	view.free()


func _test_fleet_packing() -> void:
	# The layout a real renderer reads back through get_instance_transform (checked under OpenGL).
	var buf := PackedFloat32Array()
	buf.resize(SwarmView.STRIDE * 2)
	var xf := Transform3D(Basis(Vector3(1, 2, 3), Vector3(4, 5, 6), Vector3(7, 8, 9)), Vector3(10, 11, 12))
	SwarmView.pack_instance(buf, 1, xf, Color(0.1, 0.2, 0.3, 0.4), 2.5)
	var want := PackedFloat32Array([1, 4, 7, 10, 2, 5, 8, 11, 3, 6, 9, 12, 0.1, 0.2, 0.3, 0.4, 2.5, 0, 0, 0])
	var got := buf.slice(SwarmView.STRIDE, SwarmView.STRIDE * 2)
	var same := true
	for i in want.size():
		same = same and is_equal_approx(got[i], want[i])
	check(same and buf[0] == 0.0, "instance packed as basis rows, origin, colour, phase (%s)" % str(got))


func _test_swarm_bench() -> void:
	var f := SwarmBench.synthetic_frame(200, 12.0)
	var veh: Array = f["veh"]
	var ids := {}
	var parked := 0
	var bad := 0
	var inside := true
	for v: Dictionary in veh:
		ids[v["id"]] = true
		var p: Array = v["p"]
		inside = inside and absf(float(p[0])) <= 600.0 and absf(float(p[1])) <= 600.0 and float(p[2]) <= 120.0
		if float(p[2]) == 0.0:
			parked += 1
		if not bool(v["ok"]):
			bad += 1
	check(veh.size() == 200 and ids.size() == 200 and parked == 20 and bad > 0 and inside,
			"bench swarm: 200 drones, 20 parked, some non-conforming, inside the bounds")
	# Velocity matches the motion, so the lean from it is real.
	var a: Dictionary = SwarmBench.synthetic_frame(3, 10.0)["veh"][0]
	var b: Dictionary = SwarmBench.synthetic_frame(3, 10.01)["veh"][0]
	var pa: Array = a["p"]
	var pb: Array = b["p"]
	var va: Array = a["v"]
	check(absf((float(pb[0]) - float(pa[0])) / 0.01 - float(va[0])) < 0.05
			and absf((float(pb[2]) - float(pa[2])) / 0.01 - float(va[2])) < 0.05, "bench velocity matches its positions")
	var st := SwarmBench.frame_stats([10.0, 10.0, 10.0, 40.0] as Array[float])
	check(is_equal_approx(float(st["mean_ms"]), 17.5) and is_equal_approx(float(st["max_ms"]), 40.0)
			and is_equal_approx(float(st["avg_fps"]), 57.1), "frame stats (%s)" % str(st))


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


func _test_ancestor_window() -> void:
	var key := Geo.make_key(19, 4 * 91475 + 3, 4 * 209333 + 1)
	var w := Geo.ancestor_window(key, 17)
	check(w[0] == Geo.make_key(17, 91475, 209333), "z19 tile cut from its z17 ancestor")
	check(is_equal_approx(w[1], 0.75) and is_equal_approx(w[2], 0.25) and is_equal_approx(w[3], 0.25),
			"window inside the ancestor (%s)" % str(w))
	var same := Geo.ancestor_window(key, 19)
	check(same[0] == key and same[3] == 1.0, "no cut at or above its own zoom")
	var deeper := Geo.ancestor_window(key, 22)
	check(deeper[0] == key, "deeper source zoom keeps the tile")


func _test_mesh_subrect() -> void:
	# Heights rise 1 m per pixel east and 2 m per pixel south. The south-east
	# quarter seen as its own tile must match the full tile's south-east part.
	var img := _make_tile(func(x: int, y: int) -> float: return float(x) + 2.0 * float(y))
	var full := TileMeshBuilder.build_from_image(img, TileMeshBuilder.ENCODING_TERRARIUM, 64, 1000.0, 1.0)
	var quarter := TileMeshBuilder.build_from_image(img, TileMeshBuilder.ENCODING_TERRARIUM, 32, 500.0, 1.0,
			0.5, 0.5, 0.5)
	var worst := 0.0
	for j in 33:
		for i in 33:
			var a := TileMeshBuilder.sample_grid(quarter["heights"], quarter["n"], i / 32.0, j / 32.0)
			var b := TileMeshBuilder.sample_grid(full["heights"], full["n"], 0.5 + i / 64.0, 0.5 + j / 64.0)
			worst = maxf(worst, absf(a - b))
	check(worst < 0.02, "sub-rectangle matches the full tile (worst %f m)" % worst)
	var verts: PackedVector3Array = quarter["vertices"]
	check(absf(verts[32].x - 500.0) < 0.01, "sub-rectangle mesh spans its own ground size")


func _test_detail_config() -> void:
	var cfg := TerrainConfig.new()
	check(not cfg.has_detail(), "no detail source by default")
	var tile15 := Geo.make_key(15, 5717, 13083)
	var w := Geo.merc_x_to_lon(Geo.tile_west(15, 5717))
	var e := Geo.merc_x_to_lon(Geo.tile_west(15, 5718))
	var n := Geo.merc_y_to_lat(Geo.tile_north(15, 13083))
	var s := Geo.merc_y_to_lat(Geo.tile_north(15, 13084))
	cfg.detail_url = "https://tiles.example/{z}/{x}/{y}.png"
	cfg.detail_bounds = "%.9f,%.9f,%.9f,%.9f" % [w, s, e, n]
	cfg._validate()
	check(cfg.has_detail(), "detail bounds parsed")
	var inside := Geo.make_key(19, 5717 * 16 + 7, 13083 * 16 + 9)
	var outside := Geo.make_key(19, 5718 * 16 + 1, 13083 * 16 + 9)
	check(cfg.tile_in_detail(tile15) and cfg.tile_in_detail(inside), "tiles inside the bounds")
	check(not cfg.tile_in_detail(outside), "neighbour tile only touches the bounds")
	check(cfg.max_zoom_for(inside) == 19 and cfg.max_zoom_for(outside) == cfg.max_zoom, "deeper meshes only inside")
	check(cfg.deepest_zoom() == 19, "deepest zoom")
	var src := cfg.elevation_source(inside)
	check(src["layer"] == TerrainStreamer.LAYER_DETAIL and Geo.key_z(src["src_key"]) == 17
			and is_equal_approx(src["span"], 0.25), "z19 inside: cut from a z17 detail tile")
	src = cfg.elevation_source(inside, true)
	check(src["layer"] == TerrainStreamer.LAYER_ELEVATION and src["src_key"] == tile15
			and is_equal_approx(src["span"], 1.0 / 16.0), "fallback: cut from the z15 base tile")
	src = cfg.elevation_source(tile15)
	check(src["layer"] == TerrainStreamer.LAYER_ELEVATION and src["src_key"] == tile15, "z15 stays on the base source")
	# tiles.json next to a local folder fills bounds and zooms.
	var dir := "user://test_meta_%d" % Time.get_ticks_usec()
	DirAccess.make_dir_recursive_absolute(dir)
	var f := FileAccess.open(dir + "/tiles.json", FileAccess.WRITE)
	f.store_string(JSON.stringify({"bounds": [w, s, e, n], "minzoom": 16, "maxzoom": 18}))
	f.close()
	var cfg2 := TerrainConfig.new()
	cfg2.apply_cmdline(PackedStringArray(["--detail-url=" + dir + "/{z}/{x}/{y}.png", "--no-collision"]))
	check(cfg2.has_detail() and cfg2.detail_max_zoom == 18 and cfg2.tile_in_detail(inside), "tiles.json read")
	check(not cfg2.collision_enabled, "--no-collision")
	cfg2.apply_cmdline(PackedStringArray(["--no-detail"]))
	check(not cfg2.has_detail(), "--no-detail")
	check(TerrainConfig.is_local_url("res://a/{z}.png") and TerrainConfig.is_local_url("C:/tiles/{z}.png")
			and not TerrainConfig.is_local_url("https://x/{z}.png"), "local template detection")
	DirAccess.remove_absolute(dir + "/tiles.json")
	DirAccess.remove_absolute(dir)


func _test_collision_shape() -> void:
	# A tilted, curved 200 m tile with exaggeration: rays must hit the mesh's
	# own surface. Planar cells are exact; the curved part within centimetres.
	var n := 33
	var heights := PackedFloat32Array()
	heights.resize(n * n)
	for j in n:
		for i in n:
			heights[j * n + i] = 300.0 + 2.0 * i + 1.0 * j + 3.0 * sin(i * 0.3)
	var ground := 200.0
	var body := TerrainStreamer.make_collider(heights, n, ground, 1.5)
	body.position = Vector3(1000.0, 0.0, -500.0)
	root.add_child(body)
	await physics_frame
	await physics_frame
	var space := root.get_world_3d().direct_space_state
	var worst := 0.0
	var hits := 0
	for p in [[0.5, 0.5], [0.1, 0.9], [0.77, 0.23], [0.0, 0.0], [0.999, 0.999], [0.33, 0.66]]:
		var local := Vector3(p[0] * ground, 0.0, p[1] * ground)
		var at := body.position + local
		var q := PhysicsRayQueryParameters3D.create(at + Vector3(0, 2000, 0), at - Vector3(0, 2000, 0))
		var hit := space.intersect_ray(q)
		if hit.is_empty():
			continue
		hits += 1
		# Expected: the mesh triangle under the point (bilinear on a planar part).
		var expected := TileMeshBuilder.sample_grid(heights, n, p[0], p[1]) * 1.5
		worst = maxf(worst, absf((hit["position"] as Vector3).y - expected))
	check(hits == 6, "rays hit the height-map collision (%d of 6)" % hits)
	check(worst < 0.15, "collision height matches the mesh (worst %.3f m)" % worst)
	var miss := space.intersect_ray(PhysicsRayQueryParameters3D.create(Vector3(900, 2000, 0), Vector3(900, -2000, 0)))
	check(miss.is_empty(), "no collision outside the tile")
	print("  collision shape: worst %.3f m over 6 rays" % worst)
	body.queue_free()


## End to end on synthetic local tiles: base ground at 400 m, a detail area
## at 500 m over one z15 tile with one z17 tile missing.
func _test_streamer_detail_and_collision() -> void:
	var dir := "user://test_tiles_%d" % Time.get_ticks_usec()
	var lat := 34.0556
	var lon := -117.1825
	var cx := Geo.merc_to_tile_x(Geo.lon_to_merc_x(lon), 15)
	var cy := Geo.merc_to_tile_y(Geo.lat_to_merc_y(lat), 15)
	var base_png := _make_tile(func(_x: int, _y: int) -> float: return 400.0, 64).save_png_to_buffer()
	var detail_png := _make_tile(func(_x: int, _y: int) -> float: return 500.0, 64).save_png_to_buffer()
	var photo := Image.create(32, 32, false, Image.FORMAT_RGB8)
	photo.fill(Color(0.2, 0.6, 0.3))
	var photo_jpg := photo.save_jpg_to_buffer(0.9)
	for dy in range(-2, 3):
		for dx in range(-2, 3):
			_write_tile(dir + "/base", Geo.make_key(15, cx + dx, cy + dy), base_png)
			_write_tile(dir + "/imagery", Geo.make_key(15, cx + dx, cy + dy), photo_jpg)
			if dx % 2 == 0 and dy % 2 == 0:
				_write_tile(dir + "/base", Geo.parent_key(Geo.make_key(15, cx + dx, cy + dy)), base_png)
	# The z17 tile next to the one under the centre (east, or west at the
	# edge of the z15 tile) stays missing; probe is its middle.
	var frame := GeoFrame.new(lat, lon)
	var c17x := Geo.merc_to_tile_x(Geo.lon_to_merc_x(lon), 17)
	var c17y := Geo.merc_to_tile_y(Geo.lat_to_merc_y(lat), 17)
	var mk := Geo.make_key(17, c17x + 1, c17y)
	if Geo.parent_key(Geo.parent_key(mk)) != Geo.make_key(15, cx, cy):
		mk = Geo.make_key(17, c17x - 1, c17y)
	# (Off the exact middle: that is a corner shared by four z19 bodies, where
	# a ray can slip between them under Jolt.)
	var probe := frame.tile_origin_local(mk) + Vector3(0.53, 0.0, 0.47) * frame.tile_ground_size(17)
	var sharp := Image.create(32, 32, false, Image.FORMAT_RGB8)
	sharp.fill(Color(0.8, 0.3, 0.3))
	var sharp_jpg := sharp.save_jpg_to_buffer(0.9)
	for k16 in Geo.child_keys(Geo.make_key(15, cx, cy)):
		_write_tile(dir + "/detail", k16, detail_png)
		_write_tile(dir + "/sharp", k16, sharp_jpg)
		for k17 in Geo.child_keys(k16):
			if k17 != mk:
				_write_tile(dir + "/detail", k17, detail_png)
				_write_tile(dir + "/sharp", k17, sharp_jpg)
	var w := Geo.merc_x_to_lon(Geo.tile_west(15, cx))
	var e := Geo.merc_x_to_lon(Geo.tile_west(15, cx + 1))
	var n := Geo.merc_y_to_lat(Geo.tile_north(15, cy))
	var s := Geo.merc_y_to_lat(Geo.tile_north(15, cy + 1))
	var mf := FileAccess.open(dir + "/detail/tiles.json", FileAccess.WRITE)
	mf.store_string(JSON.stringify({"bounds": [w, s, e, n], "minzoom": 16, "maxzoom": 17}))
	mf.close()
	mf = FileAccess.open(dir + "/sharp/tiles.json", FileAccess.WRITE)
	mf.store_string(JSON.stringify({"format": "jpg", "bounds": [w, s, e, n], "minzoom": 16, "maxzoom": 17}))
	mf.close()

	var cfg := TerrainConfig.new()
	cfg.center_lat = lat
	cfg.center_lon = lon
	cfg.root_zoom = 14
	cfg.max_zoom = 15
	cfg.view_radius_m = 300.0
	cfg.mesh_segments = 32
	cfg.imagery_url = dir + "/imagery/{z}/{x}/{y}.png"
	cfg.imagery_max_zoom = 15
	cfg.cache_enabled = false
	cfg.elevation_url = dir + "/base/{z}/{x}/{y}.png"
	cfg.detail_url = dir + "/detail/{z}/{x}/{y}.png"
	cfg.imagery_detail_url = dir + "/sharp/{z}/{x}/{y}.png"
	cfg.collision_radius_m = 300.0
	cfg._validate()
	check(cfg.has_detail(), "streamer test: detail source on")
	check(cfg.has_imagery_detail() and cfg.imagery_detail_max_zoom == 17, "streamer test: sharp imagery on")
	var cam := Node3D.new()
	root.add_child(cam)
	cam.position = Vector3(0.0, 515.0, 0.0)
	var streamer := TerrainStreamer.new()
	root.add_child(streamer)
	streamer.setup(cfg, cam)
	var settled := 0
	for i in 600:
		await process_frame
		var busy: int = streamer.fetcher.queued_count() + streamer.fetcher.inflight_count() \
				+ int(streamer.stats["building"]) + int(streamer.stats["requested"])
		settled = settled + 1 if busy == 0 and int(streamer.stats["visible"]) > 0 else 0
		if settled > 20:
			break
	for i in 3:
		await physics_frame
	var st := streamer.stats
	var by_zoom: Dictionary = st["visible_by_zoom"]
	print("  streamer: visible %d %s, detail %d, missing %d, colliders %d" % [st["visible"], str(by_zoom),
			st["visible_detail"], st["detail_missing"], st["colliders"]])
	check(settled > 20, "streamer settled")
	check(by_zoom.has(19), "z19 meshes under the camera inside the detail area")
	check(int(st["visible_detail"]) > 0, "detail tiles drawn")
	check(int(st["detail_missing"]) > 0, "missing detail tile fell back")
	check(absf(streamer.get_height_at(Vector3.ZERO) - 500.0) < 0.05, "ground under the camera from detail (%f)"
			% streamer.get_height_at(Vector3.ZERO))
	check(absf(streamer.get_height_at(probe) - 400.0) < 0.05, "missing detail tile uses the base ground (%f)"
			% streamer.get_height_at(probe))
	check(int(st["colliders"]) > 0, "collision near the camera")
	# Imagery: every drawn tile is textured; inside the sharp area z18-z19 tiles
	# show their part of a z17 sharp tile, and over the missing one the z15
	# base imagery instead.
	check(int(st["imagery_applied"]) >= int(st["visible"]) - int(by_zoom.get(14, 0)),
			"imagery on every tile (%d tiles, applied %d)" % [st["imagery_tiles"], st["imagery_applied"]])
	check(int(st["visible_imagery_detail"]) > 0 and int(st["imagery_detail_missing"]) > 0,
			"sharp imagery drawn (%d), missing one fell back" % st["visible_imagery_detail"])
	var z19 := Geo.make_key(19, Geo.merc_to_tile_x(frame.local_to_merc_x(Vector3.ZERO), 19),
			Geo.merc_to_tile_y(frame.local_to_merc_y(Vector3.ZERO), 19))
	var entry: TerrainStreamer.TileEntry = streamer._entries.get(z19)
	var rect: Vector4 = entry.material.get_shader_parameter("uv_rect") if entry != null and entry.material != null else Vector4.ZERO
	check(entry != null and entry.img_layer == TerrainStreamer.LAYER_IMAGERY_DETAIL and is_equal_approx(rect.z, 0.25)
			and rect.x >= 0.0 and rect.x < 1.0, "z19 tile shows 1/4 of its z17 sharp imagery (%s)" % str(rect))
	var fell_back := 0
	var fell_back_ok := true
	for key: int in streamer._visible:
		var en: TerrainStreamer.TileEntry = streamer._entries[key]
		if Geo.key_z(key) >= 17 and Geo.ancestor_window(key, 17)[0] == mk:
			fell_back += 1
			var r4: Vector4 = en.material.get_shader_parameter("uv_rect")
			fell_back_ok = fell_back_ok and en.img_layer == TerrainStreamer.LAYER_IMAGERY \
					and Geo.key_z(en.img_key) == 15 and is_equal_approx(r4.z, 1.0 / float(1 << (Geo.key_z(key) - 15)))
	check(fell_back > 0 and fell_back_ok, "tiles over the missing sharp tile use the z15 imagery (%d)" % fell_back)
	var space := root.get_world_3d().direct_space_state
	var hit := space.intersect_ray(PhysicsRayQueryParameters3D.create(Vector3(3, 2000, 4), Vector3(3, -2000, 4)))
	check(not hit.is_empty() and absf((hit["position"] as Vector3).y - 500.0) < 0.05, "ray hits the detail ground")
	hit = space.intersect_ray(PhysicsRayQueryParameters3D.create(probe + Vector3(0, 2000, 0), probe - Vector3(0, 2000, 0)))
	check(not hit.is_empty() and absf((hit["position"] as Vector3).y - 400.0) < 0.05, "ray hits the fallback ground")
	# A splat at the centre stands its lowest point on the detail ground.
	var gs := GeoSplat.new()
	gs.spec = {"path": _splat_test_path, "lat": lat, "lon": lon, "height_m": 2.0}
	gs.streamer = streamer
	root.add_child(gs)
	check(gs.resource != null and gs.place_now(), "splat placed once the ground is there")
	await process_frame
	check(absf(gs.ground - 500.0) < 0.05 and absf(gs.position.y - 502.0) < 0.05, "splat anchor on the ground + height_m (%s)"
			% str(gs.position))
	var lowest := INF
	if gs.splat != null:
		for i in 8:
			lowest = minf(lowest, (gs.splat.global_transform * gs.resource.aabb.get_endpoint(i)).y)
	check(absf(lowest - 502.0) < 0.05, "splat's lowest point stands on the anchor (%.3f)" % lowest)
	check(gs.splat != null and gs.splat.transform.basis.is_equal_approx(Basis.IDENTITY),
			"y-up splat keeps its orientation (GDGS's own turn undone)")
	gs.queue_free()
	# A ball dropped from 10 m comes to rest on the ground.
	var ball := RigidBody3D.new()
	var bs := CollisionShape3D.new()
	var sphere := SphereShape3D.new()
	sphere.radius = 0.5
	bs.shape = sphere
	ball.add_child(bs)
	root.add_child(ball)
	ball.global_position = Vector3(-5.0, 510.0, 6.0)
	for i in 240:
		await physics_frame
	check(absf(ball.global_position.y - 500.5) < 0.1, "dropped ball rests on the terrain (y %.3f)" % ball.global_position.y)
	# Climbing drops the fine tiles and their collision (the coarse tiles
	# still under the camera keep theirs).
	var colliders_low: int = streamer.stats["colliders"]
	cam.position = Vector3(0.0, 9000.0, 0.0)
	for i in 30:
		await process_frame
	var colliders_high: int = streamer.stats["colliders"]
	check(colliders_high < colliders_low, "collision follows the drawn tiles (%d -> %d)" % [colliders_low, colliders_high])
	ball.queue_free()
	streamer.queue_free()
	cam.queue_free()
	await process_frame
	_remove_tree(dir)
	DirAccess.remove_absolute(_splat_test_path)


func _test_imagery_detail_config() -> void:
	var cfg := TerrainConfig.new()
	check(not cfg.has_imagery_detail(), "no sharp imagery by default")
	var w := Geo.merc_x_to_lon(Geo.tile_west(15, 5717))
	var e := Geo.merc_x_to_lon(Geo.tile_west(15, 5718))
	var n := Geo.merc_y_to_lat(Geo.tile_north(15, 13083))
	var s := Geo.merc_y_to_lat(Geo.tile_north(15, 13084))
	var dir := "user://test_img_meta_%d" % Time.get_ticks_usec()
	DirAccess.make_dir_recursive_absolute(dir)
	var f := FileAccess.open(dir + "/tiles.json", FileAccess.WRITE)
	f.store_string(JSON.stringify({"format": "jpg", "bounds": [w, s, e, n], "minzoom": 16, "maxzoom": 18}))
	f.close()
	cfg.apply_cmdline(PackedStringArray(["--imagery-detail-url=" + dir + "/{z}/{x}/{y}.jpg"]))
	check(cfg.has_imagery_detail() and cfg.imagery_detail_min_zoom == 16 and cfg.imagery_detail_max_zoom == 18,
			"sharp imagery tiles.json read")
	var inside := Geo.make_key(19, 5717 * 16 + 7, 13083 * 16 + 9)
	var outside := Geo.make_key(19, 5718 * 16 + 1, 13083 * 16 + 9)
	var src := cfg.imagery_source(inside)
	check(src["layer"] == TerrainStreamer.LAYER_IMAGERY_DETAIL and Geo.key_z(src["key"]) == 18
			and is_equal_approx((src["rect"] as Vector3).z, 0.5), "z19 inside: half of a z18 sharp tile")
	src = cfg.imagery_source(inside, true)
	check(src["layer"] == TerrainStreamer.LAYER_IMAGERY and Geo.key_z(src["key"]) == cfg.imagery_max_zoom,
			"fallback: base imagery at its own deepest zoom")
	check(cfg.imagery_source(outside)["layer"] == TerrainStreamer.LAYER_IMAGERY, "outside: base imagery")
	check(cfg.imagery_source(Geo.make_key(15, 5717, 13083))["layer"] == TerrainStreamer.LAYER_IMAGERY,
			"above min zoom: base imagery")
	cfg.apply_cmdline(PackedStringArray(["--no-imagery-detail"]))
	check(not cfg.has_imagery_detail(), "--no-imagery-detail")
	var cfg2 := TerrainConfig.new()
	cfg2.imagery_detail_url = "res://none_here/{z}/{x}/{y}.jpg"
	cfg2._validate()
	check(not cfg2.has_imagery_detail(), "no tiles.json: sharp imagery off")
	DirAccess.remove_absolute(dir + "/tiles.json")
	DirAccess.remove_absolute(dir)
	# The shipped config: shadows on, the Redlands world folder and NAIP tiles next to the project.
	var shipped := TerrainConfig.load_from("res://terrain_config.cfg")
	check(shipped.shadows and shipped.world_path.ends_with("redlands_downtown")
			and shipped.imagery_detail_url == "res://naip_tiles/{z}/{x}/{y}.jpg", "shipped config: world, NAIP, shadows")
	check(shipped.world_file().ends_with("/data/worlds/redlands_downtown/airspace.json")
			and not shipped.world_file().contains(".."), "world path resolved beside the project (%s)" % shipped.world_file())
	shipped.apply_cmdline(PackedStringArray(["--no-world", "--no-shadows"]))
	check(shipped.world_file().is_empty() and not shipped.shadows, "--no-world --no-shadows")
	shipped.apply_cmdline(PackedStringArray(["--world=/tmp/w/airspace.json"]))
	check(shipped.world_file() == "/tmp/w/airspace.json", "--world= with a file")


## A small airspace.json as scripts/osm_to_world.py writes it.
func _airspace_dict() -> Dictionary:
	return {
		"name": "test_town", "origin": {"lat": 34.0556, "lon": -117.1825}, "bounds": [-200, -150, 200, 150],
		"ceiling_m": 120.0,
		"buildings": [
			{"osm_id": 12345, "polygon": [[0, 0], [20, 0], [20, 10], [0, 10], [0, 0]], "height": 15.0,
				"min_height": 0.0, "kind": "yes", "height_source": "levels"},
			{"osm_id": -77, "polygon": [[50, 50], [60, 50], [60, 60], [50, 50]], "height": 30.0, "min_height": 12.0,
				"kind": "yes", "height_source": "tag"},
		],
		"no_fly": [{"osm_id": 9, "polygon": [[-100, -100], [-80, -100], [-80, -80], [-100, -100]], "reason": "prison",
			"floor": 0.0, "ceiling": 1e9}],
		"roads": [],
		"hubs": [{"name": "north", "x": 10.0, "y": 100.0, "pads": 4, "pad_spacing_m": 8.0, "elevation": 0.0},
			{"name": "roof", "x": -50.0, "y": 0.0, "pads": 3, "pad_spacing_m": 6.0, "elevation": 20.0}],
	}


func _test_world_messages() -> void:
	var msgs := SwarmLink.world_messages(_airspace_dict())
	var h: Dictionary = msgs[0]
	var b: Dictionary = msgs[1]
	check(h["type"] == "hello" and h["mode"] == "world" and h["world"] == "test_town"
			and is_equal_approx(float(h["origin"]["lat"]), 34.0556), "world hello")
	check((h["no_fly"] as Array).size() == 1 and is_equal_approx(float(h["no_fly"][0]["ceiling"]), 120.0)
			and (h["no_fly"][0]["polygon"] as Array).size() == 3, "no-fly: open ring, capped at the ceiling")
	var pads: Array = h["hubs"][0]["pads"]
	check(pads.size() == 4 and is_equal_approx(float(pads[0][0]), 6.0) and is_equal_approx(float(pads[0][1]), 96.0)
			and is_equal_approx(float(pads[3][0]), 14.0) and is_equal_approx(float(pads[3][1]), 104.0),
			"hub pads as Hub.pad_positions (%s)" % str(pads))
	var pads3: Array = h["hubs"][1]["pads"]
	check(pads3.size() == 3 and is_equal_approx(float(pads3[2][0]), -53.0) and is_equal_approx(float(pads3[2][1]), 3.0)
			and is_equal_approx(float(h["hubs"][1]["z"]), 20.0), "3 pads in a 2 x 2 grid, rooftop height (%s)" % str(pads3))
	var bl: Array = b["b"]
	check(b["type"] == "buildings" and bl.size() == 2 and (bl[0]["ring"] as Array).size() == 4
			and is_equal_approx(float(bl[0]["top"]), 15.0) and is_equal_approx(float(bl[1]["base"]), 12.0)
			and bl[1]["src"] == "tag", "buildings message from the airspace")
	# Gazebo's shade, (osm_id * 2654435761) % 1000 in Python: 12345 -> 545, -77 -> 403.
	var g := SwarmLayers.gazebo_shade(12345)
	check(is_equal_approx(g.r, 0.55 + 0.25 * 0.545) and is_equal_approx(g.b, g.r * 0.92), "Gazebo grey for 12345")
	check(is_equal_approx(SwarmLayers.gazebo_shade(-77).r, 0.55 + 0.25 * 0.403), "Gazebo grey for a negative id")
	check(SwarmLink.open_ring([[1, 2], [3, 4]]).size() == 2, "open ring stays open")


func _test_timeline() -> void:
	check(SwarmTimeline.span_of({"mode": "replay", "span": [10.0, 610.0]}) == PackedFloat64Array([10.0, 610.0]), "replay span")
	check(SwarmTimeline.span_of({"mode": "live", "span": [0.0, 10.0]}).is_empty(), "live has no timeline")
	check(SwarmTimeline.span_of({"mode": "replay", "span": [5.0, 5.0]}).is_empty(), "empty span has no timeline")
	check(is_equal_approx(SwarmTimeline.x_to_t(250.0, 1000.0, 100.0, 500.0), 200.0), "x to t")
	check(is_equal_approx(SwarmTimeline.x_to_t(-5.0, 1000.0, 100.0, 500.0), 100.0)
			and is_equal_approx(SwarmTimeline.x_to_t(2000.0, 1000.0, 100.0, 500.0), 500.0), "x to t clamps")
	check(is_equal_approx(SwarmTimeline.t_to_x(300.0, 1000.0, 100.0, 500.0), 500.0), "t to x")
	var ev: Array = [{"t": 50.0, "warn": false}, {"t": 10.0, "warn": true}, {"t": 120.0, "warn": true}]
	var all := SwarmTimeline.times_of(ev)
	check(all == PackedFloat64Array([10.0, 50.0, 120.0]), "event times sorted (%s)" % str(all))
	check(SwarmTimeline.times_of(ev, "t", true) == PackedFloat64Array([10.0, 120.0]), "warnings only")
	check(SwarmTimeline.times_of([{"t0": 7.0}, {"t0": 3.0}], "t0") == PackedFloat64Array([3.0, 7.0]), "LoS start times")
	# From t = 0: next is the 10 s event, landing 3 s before it.
	var j := SwarmTimeline.jump_target(all, 0.0, true, 0.0, 200.0)
	check(is_equal_approx(j[0], 7.0) and is_equal_approx(j[1], 10.0), "next event from the start (%s)" % str(j))
	# After that jump (t = 7), next goes on to 50 s, not 10 s again; previous from 47 goes back to 10 s.
	j = SwarmTimeline.jump_target(all, 7.0, true, 0.0, 200.0)
	check(is_equal_approx(j[1], 50.0), "next event moves on (%s)" % str(j))
	j = SwarmTimeline.jump_target(all, 47.0, false, 0.0, 200.0)
	check(is_equal_approx(j[1], 10.0) and is_equal_approx(j[0], 7.0), "previous event (%s)" % str(j))
	check(is_nan(SwarmTimeline.jump_target(all, 117.0, true, 0.0, 200.0)[0]), "no event after the last")
	check(is_nan(SwarmTimeline.jump_target(all, 0.0, false, 0.0, 200.0)[0]), "no event before the first")
	# An event in the first seconds lands on the start of the span, not before it.
	j = SwarmTimeline.jump_target(PackedFloat64Array([101.0]), 90.0, true, 100.0, 200.0)
	check(is_equal_approx(j[0], 100.0) and is_equal_approx(j[1], 101.0), "jump clamps to the span (%s)" % str(j))
	check(SwarmTimeline.event_near(ev, 49.0, 2.0).get("t") == 50.0, "event near a time")
	check(SwarmTimeline.event_near(ev, 80.0, 2.0).is_empty(), "no event near")
	check(SwarmTimeline.event_near([{"t0": 30.0, "a": 1}], 30.5, 1.0).get("a") == 1, "LoS near a time")
	check(SwarmTimeline.clock_text(3725.9) == "1:02:05" and SwarmTimeline.clock_text(-3.0) == "0:00:00", "clock text")


func _test_event_list() -> void:
	var link := SwarmLink.new()
	link.set_event_list({"type": "events", "ev": [{"t": 9.0, "text": "b"}, {"t": 2.0, "text": "a"}, "junk"],
			"los": [{"t0": 30.0, "a": 1, "b": 2}, {"t0": 12.0, "a": 0, "b": 3}]})
	check(link.has_event_list and link.run_events.size() == 2 and float(link.run_events[0]["t"]) == 2.0, "event list sorted")
	check(link.run_los.size() == 2 and float(link.run_los[0]["t0"]) == 12.0, "LoS list sorted")
	# Without the server's list, events from frames are kept once each.
	var seen := SwarmLink.new()
	seen.add_seen_events([{"t": 5.0, "text": "x"}, {"t": 1.0, "text": "y"}])
	seen.add_seen_events([{"t": 5.0, "text": "x"}, {"t": 5.0, "text": "z"}])
	check(seen.run_events.size() == 3 and float(seen.run_events[0]["t"]) == 1.0 and not seen.has_event_list,
			"seen events deduplicated and sorted (%d)" % seen.run_events.size())
	link.free()
	seen.free()


func _test_recorder_math() -> void:
	var span := PackedFloat64Array([100.0, 700.0])
	check(SwarmRecorder.record_range(span, NAN, NAN) == PackedFloat64Array([100.0, 700.0]), "record the whole run")
	check(SwarmRecorder.record_range(span, 50.0, 900.0) == PackedFloat64Array([100.0, 700.0]), "record range clamps")
	check(SwarmRecorder.record_range(span, 300.0, 200.0) == PackedFloat64Array([300.0, 300.0]), "record range ordered")
	# 60 video frames per second at x2: each frame moves the replay 1/30 s, rounded to the server's 1 ms.
	var t := 100.0
	for i in 60:
		t = SwarmRecorder.next_time(t, 1.0 / 60.0, 2.0)
	check(absf(t - 102.0) < 0.02, "60 frames at x2 = 2 s of sim time (%f)" % t)
	check(is_equal_approx(SwarmRecorder.next_time(1.0, 1.0 / 60.0, 1.0), 1.017), "frame time rounded to 1 ms")
	var ev: Array = [{"t": 1.0}, {"t": 2.0}, {"t": 2.5}, {"t": 4.0}]
	var b := SwarmRecorder.events_between(ev, 1.0, 2.5)
	check(b.size() == 2 and float(b[0]["t"]) == 2.0 and float(b[1]["t"]) == 2.5, "events in (a, b]")
	check(SwarmRecorder.movie_path().is_empty(), "not in Movie Maker mode in tests")


func _test_orbit_math() -> void:
	var t := Vector3(100, 400, -50)
	var p := FlyCamera.orbit_position(t, 200.0, 0.0, PI / 6.0)
	check(p.is_equal_approx(t + Vector3(0, 100, 200.0 * cos(PI / 6.0))), "orbit heading 0: south of the target")
	p = FlyCamera.orbit_position(t, 200.0, PI / 2.0, 0.0)
	check(p.is_equal_approx(t + Vector3(200, 0, 0)), "orbit heading 90: east of the target")
	var cam := FlyCamera.new()
	root.add_child(cam)
	await process_frame
	cam.orbit_from(Vector3(130, 440, -10), t)
	check(cam.orbiting and is_equal_approx(cam.orbit_distance, Vector3(30, 40, 40).length())
			and cam.global_position.is_equal_approx(Vector3(130, 440, -10)), "orbit_from keeps the camera where it is")
	check((-cam.global_transform.basis.z).is_equal_approx((t - cam.global_position).normalized()), "orbit looks at the target")
	cam.stop_orbit()
	check(not cam.orbiting, "orbit stops")
	cam.queue_free()


## SwarmLink.load_world on a file: hello and buildings arrive, as from a feed.
func _test_world_file_load() -> void:
	var path := "user://test_world_%d.json" % Time.get_ticks_usec()
	var f := FileAccess.open(path, FileAccess.WRITE)
	f.store_string(JSON.stringify(_airspace_dict()))
	f.close()
	var link := SwarmLink.new()
	root.add_child(link)
	var got := []
	link.hello_received.connect(func(m: Dictionary) -> void: got.append(m["type"]))
	link.buildings_received.connect(func(m: Dictionary) -> void: got.append(m["type"]))
	check(not link.load_world("user://no_such_world.json") and got.is_empty(), "missing world file: nothing happens")
	check(link.load_world(path) and got == ["hello", "buildings"], "world file emits hello then buildings")
	check((link.buildings["b"] as Array).size() == 2 and link.state_text() == "world file, no feed",
			"buildings kept; state says no feed (%s)" % link.state_text())
	link.queue_free()
	DirAccess.remove_absolute(path)


func _write_tile(root_dir: String, key: int, bytes: PackedByteArray) -> void:
	var path := Geo.format_url(root_dir + "/{z}/{x}/{y}.png", key)
	DirAccess.make_dir_recursive_absolute(path.get_base_dir())
	var f := FileAccess.open(path, FileAccess.WRITE)
	f.store_buffer(bytes)
	f.close()


func _remove_tree(dir_path: String) -> void:
	var d := DirAccess.open(dir_path)
	if d == null:
		return
	for f in d.get_files():
		DirAccess.remove_absolute(dir_path + "/" + f)
	for sub in d.get_directories():
		_remove_tree(dir_path + "/" + sub)
	DirAccess.remove_absolute(dir_path)


var _splat_test_path := ""


func _test_splat_spec() -> void:
	var spec := GeoSplat.parse_arg("res://splats/a.ply@34.055,-117.181,3.5")
	check(spec.get("path") == "res://splats/a.ply" and is_equal_approx(spec["lat"], 34.055)
			and is_equal_approx(spec["lon"], -117.181) and is_equal_approx(spec["height_m"], 3.5), "--splat parsing")
	check(GeoSplat.parse_arg("C:/caps/x.ply@34.0,-117.0").get("path") == "C:/caps/x.ply", "--splat with a drive path")
	check(GeoSplat.parse_arg("nolatlon.ply").is_empty(), "--splat without a position is rejected")
	var cfg := TerrainConfig.new()
	cfg.apply_cmdline(PackedStringArray(["--splat=res://a.ply@34.0,-117.0", "--splat=res://b.ply@34.1,-117.1,2"]))
	check(cfg.splats.size() == 2 and cfg.splats[1]["path"] == "res://b.ply", "two --splat arguments")
	cfg.apply_cmdline(PackedStringArray(["--no-splats"]))
	check(cfg.splats.is_empty(), "--no-splats")
	var path := "user://test_splats_%d.cfg" % Time.get_ticks_usec()
	var f := FileAccess.open(path, FileAccess.WRITE)
	f.store_string('[splats]\nitems=[{"path": "res://t.ply", "lat": 34.05, "lon": -117.18, "up": "colmap"}, {"lat": 1}]\n')
	f.close()
	var from_file := TerrainConfig.load_from(path)
	check(from_file.splats.size() == 1 and from_file.splats[0]["up"] == "colmap", "[splats] items read, bad item skipped")
	DirAccess.remove_absolute(path)
	# Placement maths on a 2 x 22 x 2 m box centred on its mean point.
	var box := AABB(Vector3(-1, -11, -1), Vector3(2, 22, 2))
	var t := GeoSplat.model_transform(box, "y", 0.0, 1.0, "bottom")
	check(t.basis.is_equal_approx(Basis.IDENTITY) and is_equal_approx(t.origin.y, 11.0), "y-up: lifted onto the ground")
	t = GeoSplat.model_transform(box, "colmap", 0.0, 1.0, "bottom")
	check((t.basis * Vector3.UP).is_equal_approx(Vector3.DOWN) and is_equal_approx(t.origin.y, 11.0),
			"colmap: turned upright, still lifted")
	t = GeoSplat.model_transform(box, "y", 90.0, 2.0, "bottom")
	check((t.basis * Vector3.RIGHT).is_equal_approx(Vector3(0, 0, 2)) and is_equal_approx(t.origin.y, 22.0),
			"heading 90 turns east to south, scale 2 doubles the lift (%s)" % str(t.basis * Vector3.RIGHT))
	check(GeoSplat.model_transform(box, "y", 0.0, 1.0, "center").origin == Vector3.ZERO, "anchor center: no lift")


## A tiny standard 3DGS PLY written here, read back with the runtime decoder.
func _test_splat_runtime_load() -> void:
	var path := "user://test_splat_%d.ply" % Time.get_ticks_usec()
	var props := ["x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2",
		"rot_0", "rot_1", "rot_2", "rot_3"]
	var n := 200
	var f := FileAccess.open(path, FileAccess.WRITE)
	var header := "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n
	for p in props:
		header += "property float %s\n" % p
	header += "end_header\n"
	f.store_buffer(header.to_utf8_buffer())
	for i in n:
		var y := 10.0 * i / (n - 1)
		for v in [0.3 * cos(i), y, 0.3 * sin(i), 0.5, 0.2, -0.3, 2.0, -2.0, -2.0, -2.0, 1.0, 0.0, 0.0, 0.0]:
			f.store_float(v)
	f.close()
	var r := GeoSplat.load_resource(path)
	check(r.get("ok", false), "runtime splat decode (%s)" % str(r.get("message", "")))
	if r.get("ok", false):
		var res: GaussianResource = r["resource"]
		check(res.point_count == n, "splat point count (%d)" % res.point_count)
		check(res.aabb.size.y > 9.9 and res.aabb.size.y < 11.0, "splat box spans the column (%s)" % str(res.aabb))
	check(not GeoSplat.load_resource("user://missing.ply").get("ok", true), "missing splat file reported")
	_splat_test_path = path
