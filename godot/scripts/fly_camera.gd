class_name FlyCamera
extends Camera3D
## Free-fly camera.
##   Right mouse (hold) or Tab: look around   W/A/S/D: move   Q/E or Ctrl/Space: down/up
##   Shift: 5x faster   Mouse wheel: change speed   Esc: release mouse
##   K: orbit the ground point in the middle of the screen (no feed needed),
##   circling slowly; right mouse turns and tilts, wheel zooms, any move key
##   or K again goes back to flying.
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

## Orbit mode (K).
var orbiting := false
var orbit_target := Vector3.ZERO
var orbit_distance := 300.0
var orbit_heading := 0.0 ## Radians, camera position around the target (0 = south of it).
var orbit_elevation := 0.5 ## Radians above the horizon.
## Radians per second the orbit circles on its own.
var orbit_spin := 0.08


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
			if orbiting:
				orbit_distance = maxf(orbit_distance / 1.15, 15.0)
			else:
				_speed_mult = minf(_speed_mult * 1.25, 50.0)
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			if orbiting:
				orbit_distance = minf(orbit_distance * 1.15, 20000.0)
			else:
				_speed_mult = maxf(_speed_mult / 1.25, 0.02)
	elif event is InputEventMouseMotion and _looking and orbiting:
		var om := event as InputEventMouseMotion
		orbit_heading -= om.relative.x * mouse_sensitivity
		orbit_elevation = clampf(orbit_elevation + om.relative.y * mouse_sensitivity, 0.05, 1.5)
	elif event is InputEventMouseMotion and _looking:
		var mm := event as InputEventMouseMotion
		_yaw -= mm.relative.x * mouse_sensitivity
		_pitch = clampf(_pitch - mm.relative.y * mouse_sensitivity, -1.55, 1.55)
		rotation = Vector3(_pitch, _yaw, 0.0)
	elif event is InputEventKey and event.pressed and not event.echo:
		var k := event as InputEventKey
		if k.keycode == KEY_TAB:
			_set_looking(not _looking)
		elif k.keycode == KEY_K:
			if orbiting:
				stop_orbit()
			else:
				start_orbit()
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


## Starts circling the ground point in the middle of the view (or a point
## 300 m ahead when the view misses the ground).
func start_orbit() -> void:
	var fwd := -global_transform.basis.z
	var hit: Variant = ground_hit(global_position, fwd)
	orbit_target = hit if hit != null else global_position + fwd * 300.0
	orbit_from(global_position, orbit_target)


## Orbit `target` from where `from` is (keeps that distance and angle).
func orbit_from(from: Vector3, target: Vector3) -> void:
	var off := from - target
	orbit_target = target
	orbit_distance = maxf(off.length(), 15.0)
	orbit_elevation = clampf(asin(clampf(off.y / orbit_distance, -1.0, 1.0)), 0.05, 1.5)
	orbit_heading = atan2(off.x, off.z)
	orbiting = true
	_apply_orbit()


func stop_orbit() -> void:
	orbiting = false
	_sync_angles()


## Camera position on the orbit: heading 0 is south of the target (+Z).
static func orbit_position(target: Vector3, distance: float, heading: float, elevation: float) -> Vector3:
	var flat := distance * cos(elevation)
	return target + Vector3(flat * sin(heading), distance * sin(elevation), flat * cos(heading))


func _apply_orbit() -> void:
	var p := orbit_position(orbit_target, orbit_distance, orbit_heading, orbit_elevation)
	if streamer != null:
		var g := streamer.get_height_at(p)
		if not is_nan(g):
			p.y = maxf(p.y, g + min_clearance)
	global_position = p
	if p.distance_to(orbit_target) > 0.01:
		look_at(orbit_target, Vector3.UP)


## First point where a ray meets the loaded terrain, or null (steps grow
## with distance; good to a few meters).
func ground_hit(from: Vector3, dir: Vector3, max_dist: float = 30000.0) -> Variant:
	if streamer == null:
		return null
	var d := dir.normalized()
	var t := 0.0
	var step := 2.0
	var prev := from
	while t < max_dist:
		t += step
		var p := from + d * t
		var g := streamer.get_height_at(p)
		if not is_nan(g) and p.y <= g:
			# Refine between the last point above ground and this one.
			var a := prev
			var b := p
			for i in 12:
				var m := (a + b) * 0.5
				var gm := streamer.get_height_at(m)
				if not is_nan(gm) and m.y <= gm:
					b = m
				else:
					a = m
			return b
		prev = p
		step = maxf(2.0, t * 0.01)
	return null


func _process(delta: float) -> void:
	if autopilot:
		return
	if orbiting:
		var moving := Input.is_key_pressed(KEY_W) or Input.is_key_pressed(KEY_S) or Input.is_key_pressed(KEY_A) \
				or Input.is_key_pressed(KEY_D) or Input.is_key_pressed(KEY_Q) or Input.is_key_pressed(KEY_E)
		if moving:
			stop_orbit()
		else:
			orbit_heading += orbit_spin * delta
			_apply_orbit()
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
