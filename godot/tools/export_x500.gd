extends SceneTree
## Writes the built-in x500 (DroneModel.build_x500) to res://models/x500.glb,
## the default drone model. Run after changing the model:
##   godot --headless --path . -s res://tools/export_x500.gd [-- --out=path.glb]


func _initialize() -> void:
	var out := "res://models/x500.glb"
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--out="):
			out = arg.trim_prefix("--out=")
	var root := DroneModel.build_x500()
	var doc := GLTFDocument.new()
	var state := GLTFState.new()
	var err := doc.append_from_scene(root, state)
	if err == OK:
		err = doc.write_to_filesystem(state, ProjectSettings.globalize_path(out) if out.begins_with("res://") else out)
	root.free()
	print("x500: wrote %s (error %d)" % [out, err])
	quit(0 if err == OK else 1)
