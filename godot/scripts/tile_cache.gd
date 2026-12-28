class_name TileCache
extends RefCounted
## Disk cache of raw tile bytes: <dir>/<layer>/<z>/<x>/<y>.bin
## Raw bytes are stored exactly as downloaded, so a second run (or --offline)
## loads without the network.

var root := "user://tile_cache"
var enabled := true


func _init(dir: String = "user://tile_cache", is_enabled: bool = true) -> void:
	root = dir.trim_suffix("/")
	enabled = is_enabled
	if enabled:
		DirAccess.make_dir_recursive_absolute(root)


func path_for(layer: String, key: int) -> String:
	return "%s/%s/%d/%d/%d.bin" % [root, layer, Geo.key_z(key), Geo.key_x(key), Geo.key_y(key)]


func has(layer: String, key: int) -> bool:
	return enabled and FileAccess.file_exists(path_for(layer, key))


func read(layer: String, key: int) -> PackedByteArray:
	if not enabled:
		return PackedByteArray()
	var path := path_for(layer, key)
	if not FileAccess.file_exists(path):
		return PackedByteArray()
	return FileAccess.get_file_as_bytes(path)


func write(layer: String, key: int, bytes: PackedByteArray) -> bool:
	if not enabled or bytes.is_empty():
		return false
	var path := path_for(layer, key)
	DirAccess.make_dir_recursive_absolute(path.get_base_dir())
	# Write to a temp file, then rename, so a crash never leaves half a tile.
	var tmp := path + ".tmp"
	var f := FileAccess.open(tmp, FileAccess.WRITE)
	if f == null:
		return false
	f.store_buffer(bytes)
	f.close()
	return DirAccess.rename_absolute(tmp, path) == OK


## Total size in bytes and file count (walks the folder; call rarely).
func stats() -> Dictionary:
	var out := {"files": 0, "bytes": 0}
	if enabled:
		_walk(root, out)
	return out


func _walk(dir_path: String, out: Dictionary) -> void:
	var dir := DirAccess.open(dir_path)
	if dir == null:
		return
	for f in dir.get_files():
		out["files"] += 1
		out["bytes"] += FileAccess.get_size(dir_path + "/" + f)
	for d in dir.get_directories():
		_walk(dir_path + "/" + d, out)


## Deletes every cached tile.
func clear() -> void:
	_remove_tree(root)
	DirAccess.make_dir_recursive_absolute(root)


func _remove_tree(dir_path: String) -> void:
	var dir := DirAccess.open(dir_path)
	if dir == null:
		return
	for f in dir.get_files():
		DirAccess.remove_absolute(dir_path + "/" + f)
	for d in dir.get_directories():
		_remove_tree(dir_path + "/" + d)
	DirAccess.remove_absolute(dir_path)
