class_name FlyCamera
extends Camera3D
## Free-fly camera.
##   Right mouse (hold) or Tab: look around   W/A/S/D: move   Q/E or Ctrl/Space: down/up
##   Shift: 5x faster   Mouse wheel: change speed   Esc: release mouse
## Speed scales with height above ground, so you can cross the valley from
## 10 km up and still move slowly at street level.

@export var speed_factor := 1.0 ## Meters/second per meter above ground.
@export var min_speed := 15.0
@export var mouse_sensitivity := 0.003
@export var min_clearance := 2.0

var streamer: TerrainStreamer
## When true (benchmark), input is ignored and position is driven externally.
var autopilot := false

var _yaw := 0.0
var _pitch := 0.0
var _speed_mult := 1.0
var _looking := false


func _ready() -> void:
	_sync_angles()


## Call after setting the transform from code.
func _sync_angles() -> void:
	var r := global_transform.basis.get_euler()
	_pitch = r.x
	_yaw = r.y


func look_from(from: Vector3, target: Vector3) -> void:
	global_position = from
	look_at(target, Vector3.UP)
	_sync_angles()


func _unhandled_input(event: InputEvent) -> void:
	if autopilot:
		return
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_RIGHT:
			_set_looking(mb.pressed)
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_UP:
			_speed_mult = minf(_speed_mult * 1.25, 50.0)
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_speed_mult = maxf(_speed_mult / 1.25, 0.02)
	elif event is InputEventMouseMotion and _looking:
		var mm := event as InputEventMouseMotion
		_yaw -= mm.relative.x * mouse_sensitivity
		_pitch = clampf(_pitch - mm.relative.y * mouse_sensitivity, -1.55, 1.55)
		rotation = Vector3(_pitch, _yaw, 0.0)
	elif event is InputEventKey and event.pressed and not event.echo:
		var k := event as InputEventKey
		if k.keycode == KEY_TAB:
			_set_looking(not _looking)
		elif k.keycode == KEY_ESCAPE:
			_set_looking(false)


func _set_looking(on: bool) -> void:
	_looking = on
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if on else Input.MOUSE_MODE_VISIBLE


func height_above_ground() -> float:
	if streamer == null:
		return NAN
	var g := streamer.get_height_at(global_position)
	return NAN if is_nan(g) else global_position.y - g


func _process(delta: float) -> void:
	if autopilot:
		return
	var dir := Vector3.ZERO
	if Input.is_key_pressed(KEY_W): dir -= global_transform.basis.z
	if Input.is_key_pressed(KEY_S): dir += global_transform.basis.z
	if Input.is_key_pressed(KEY_A): dir -= global_transform.basis.x
	if Input.is_key_pressed(KEY_D): dir += global_transform.basis.x
	if Input.is_key_pressed(KEY_E) or Input.is_key_pressed(KEY_SPACE): dir += Vector3.UP
	if Input.is_key_pressed(KEY_Q) or Input.is_key_pressed(KEY_CTRL): dir -= Vector3.UP
	if dir != Vector3.ZERO:
		var agl := height_above_ground()
		var base := maxf(min_speed, (agl if not is_nan(agl) else global_position.y) * speed_factor)
		var boost := 5.0 if Input.is_key_pressed(KEY_SHIFT) else 1.0
		global_position += dir.normalized() * base * _speed_mult * boost * delta
	# Never go below the ground.
	if streamer != null:
		var g := streamer.get_height_at(global_position)
		if not is_nan(g) and global_position.y < g + min_clearance:
			global_position.y = g + min_clearance
