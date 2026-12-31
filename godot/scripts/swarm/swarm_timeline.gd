class_name SwarmTimeline
extends Control
## The replay timeline: a bar along the bottom of the window with the run's
## span, the replay time, a tick for each event (red when it is a warning) and
## a band for each loss of separation (amber terminal, magenta en-route, as the
## GIS layers draw them). Click or drag on it to seek.
##
## Keys: X / Z jump to the next / previous event (with Shift: warnings only),
## M jump to the next loss of separation (Shift+M: the previous one). A jump
## lands JUMP_LEAD_S before the event, so you see it happen.
##
## The events come from the server's events message (swarm_sim/cesium/protocol.py
## events_msg), sent once in replay. Live feeds have no timeline.

const JUMP_LEAD_S := 3.0
## Events closer than this to the jump anchor count as "here", not next.
const SAME_EVENT_S := 0.5
const BAR_HEIGHT := 18.0
const MARGIN := 12.0
const SEEK_EVERY_S := 0.1
const COLOR_BG := Color(0.0, 0.0, 0.0, 0.55)
const COLOR_PLAYED := Color(0.35, 0.55, 0.85, 0.55)
const COLOR_EVENT := Color(0.85, 0.85, 0.85, 0.8)
const COLOR_WARN := Color(0.95, 0.25, 0.2, 0.95)
const COLOR_LOS_ENROUTE := Color(0.9, 0.2, 0.85, 0.85)
const COLOR_LOS_TERMINAL := Color(1.0, 0.7, 0.1, 0.85)
const COLOR_HEAD := Color(1.0, 1.0, 1.0)

var link: SwarmLink
var view: SwarmView
## False while the recorder drives the clock: clicks and jump keys do nothing.
var interactive := true

var _dragging := false
var _drag_t := NAN
var _hover_x := -1.0
var _seek_timer := 0.0
var _hover_label: Label
var _time_label: Label
## Shown for a few seconds after a jump: what it jumped to.
var _note := ""
var _note_timer := 0.0


func setup(p_link: SwarmLink, p_view: SwarmView) -> void:
	link = p_link
	view = p_view


func _ready() -> void:
	anchor_left = 0.0
	anchor_right = 1.0
	anchor_top = 1.0
	anchor_bottom = 1.0
	offset_left = MARGIN
	offset_right = -MARGIN
	# Only the bar takes the mouse; the labels sit above it, outside the rect.
	offset_top = -(BAR_HEIGHT + 36.0)
	offset_bottom = -36.0 # Above the attribution line.
	mouse_filter = Control.MOUSE_FILTER_STOP
	_time_label = _make_label(13)
	_time_label.position = Vector2(0.0, -22.0)
	_hover_label = _make_label(12)
	_hover_label.visible = false


func _make_label(size: int) -> Label:
	var l := Label.new()
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_outline_color", Color.BLACK)
	l.add_theme_constant_override("outline_size", 3)
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(l)
	return l


# ---------------------------------------------------------------- pure helpers (tested)

## [t0, t1] of the run from hello, or [] when there is no replay span.
static func span_of(hello: Dictionary) -> PackedFloat64Array:
	if str(hello.get("mode", "")) != "replay":
		return PackedFloat64Array()
	var s: Variant = hello.get("span", [])
	if not s is Array or (s as Array).size() < 2:
		return PackedFloat64Array()
	var t0 := float(s[0])
	var t1 := float(s[1])
	return PackedFloat64Array([t0, t1]) if t1 > t0 else PackedFloat64Array()


## Bar x (0 .. width) to sim time, clamped to the span.
static func x_to_t(x: float, width: float, t0: float, t1: float) -> float:
	if width <= 0.0:
		return t0
	return lerpf(t0, t1, clampf(x / width, 0.0, 1.0))


static func t_to_x(t: float, width: float, t0: float, t1: float) -> float:
	if t1 <= t0:
		return 0.0
	return clampf((t - t0) / (t1 - t0), 0.0, 1.0) * width


## Event times, optionally only warnings. Events are {t, warn}; LoS are {t0}.
static func times_of(events: Array, key: String = "t", warn_only: bool = false) -> PackedFloat64Array:
	var out := PackedFloat64Array()
	for e: Variant in events:
		if not e is Dictionary:
			continue
		if warn_only and not bool((e as Dictionary).get("warn", false)):
			continue
		out.append(float((e as Dictionary).get(key, 0.0)))
	out.sort()
	return out


## Where a jump from replay time t goes: JUMP_LEAD_S before the first event
## after (forward) or the last event before (back) the anchor t + JUMP_LEAD_S,
## which is where the previous jump's event sits. NAN when there is none.
## Returns [target time, event time].
static func jump_target(times: PackedFloat64Array, t: float, forward: bool, t0: float, t1: float) -> PackedFloat64Array:
	var anchor := t + JUMP_LEAD_S
	var found := NAN
	if forward:
		for x in times:
			if x > anchor + SAME_EVENT_S:
				found = x
				break
	else:
		for i in range(times.size() - 1, -1, -1):
			if times[i] < anchor - SAME_EVENT_S:
				found = times[i]
				break
	if is_nan(found):
		return PackedFloat64Array([NAN, NAN])
	var target := found - JUMP_LEAD_S
	if t1 > t0:
		target = clampf(target, t0, t1)
	return PackedFloat64Array([target, found])


## The event nearest to time t within tol seconds, or {}.
static func event_near(events: Array, t: float, tol: float) -> Dictionary:
	var best: Dictionary = {}
	var best_d := tol
	for e: Variant in events:
		if not e is Dictionary:
			continue
		var d := absf(float((e as Dictionary).get("t", (e as Dictionary).get("t0", 0.0))) - t)
		if d <= best_d:
			best_d = d
			best = e
	return best


static func clock_text(t: float) -> String:
	var s := maxi(0, int(floor(t)))
	return "%d:%02d:%02d" % [s / 3600, (s / 60) % 60, s % 60]


# ---------------------------------------------------------------- drawing

func _span() -> PackedFloat64Array:
	return PackedFloat64Array() if link == null else span_of(link.hello)


func _bar_rect() -> Rect2:
	return Rect2(0.0, 0.0, maxf(size.x, 1.0), BAR_HEIGHT)


func _process(delta: float) -> void:
	var span := _span()
	visible = span.size() == 2
	if not visible:
		return
	_seek_timer -= delta
	if _dragging and _seek_timer <= 0.0 and not is_nan(_drag_t):
		_seek_timer = SEEK_EVERY_S
		link.send_command("seek", {"t": _drag_t})
	_note_timer -= delta
	if _note_timer <= 0.0:
		_note = ""
	var t := _drag_t if _dragging and not is_nan(_drag_t) else view.sim_t
	var los_n := link.run_los.size()
	_time_label.text = "%s / %s   %d events%s%s" % [clock_text(t - span[0]), clock_text(span[1] - span[0]),
			link.run_events.size(),
			"" if not link.has_event_list else ("   %d losses of separation" % los_n if los_n > 0 else "   no LoS list"),
			"" if _note.is_empty() else "   " + _note]
	_update_hover(span)
	queue_redraw()


func _update_hover(span: PackedFloat64Array) -> void:
	var r := _bar_rect()
	if _hover_x < 0.0 or not interactive:
		_hover_label.visible = false
		return
	var t := x_to_t(_hover_x - r.position.x, r.size.x, span[0], span[1])
	var px := (span[1] - span[0]) / r.size.x # Sim seconds per pixel.
	var e := event_near(link.run_events, t, maxf(px * 4.0, 0.5))
	var l := event_near(link.run_los, t, maxf(px * 4.0, 0.5))
	var text := clock_text(t - span[0])
	if not l.is_empty():
		text += "   loss of separation: vehicles %s and %s, %.1f m, %s" % [str(l.get("a", "?")), str(l.get("b", "?")),
				float(l.get("d", 0.0)), "terminal" if bool(l.get("terminal", false)) else "en-route"]
	elif not e.is_empty():
		text += "   " + str(e.get("text", e.get("kind", "")))
	_hover_label.text = text
	_hover_label.visible = true
	_hover_label.position = Vector2(clampf(_hover_x, r.position.x, maxf(r.end.x - 420.0, r.position.x)),
			r.position.y - 42.0)


func _draw() -> void:
	var span := _span()
	if span.size() != 2 or view == null:
		return
	var r := _bar_rect()
	draw_rect(r, COLOR_BG)
	var t := _drag_t if _dragging and not is_nan(_drag_t) else view.sim_t
	var head := r.position.x + t_to_x(t, r.size.x, span[0], span[1])
	draw_rect(Rect2(r.position, Vector2(head - r.position.x, r.size.y)), COLOR_PLAYED)
	# Losses of separation as bands in the lower half (at least 2 px wide).
	for e: Dictionary in link.run_los:
		var x0 := r.position.x + t_to_x(float(e.get("t0", 0.0)), r.size.x, span[0], span[1])
		var x1 := r.position.x + t_to_x(float(e.get("t1", e.get("t0", 0.0))), r.size.x, span[0], span[1])
		var c := COLOR_LOS_TERMINAL if bool(e.get("terminal", false)) else COLOR_LOS_ENROUTE
		draw_rect(Rect2(x0, r.position.y + r.size.y * 0.5, maxf(x1 - x0, 2.0), r.size.y * 0.5), c)
	# Events as ticks in the upper half; warnings drawn last so they stay on top.
	for pass_warn in [false, true]:
		for e: Dictionary in link.run_events:
			if bool(e.get("warn", false)) != pass_warn:
				continue
			var x := r.position.x + t_to_x(float(e.get("t", 0.0)), r.size.x, span[0], span[1])
			draw_line(Vector2(x, r.position.y), Vector2(x, r.position.y + r.size.y * 0.55),
					COLOR_WARN if pass_warn else COLOR_EVENT, 2.0 if pass_warn else 1.0)
	draw_rect(Rect2(head - 1.5, r.position.y - 3.0, 3.0, r.size.y + 6.0), COLOR_HEAD)


# ---------------------------------------------------------------- input

func _gui_input(event: InputEvent) -> void:
	if not interactive:
		return
	var span := _span()
	if span.size() != 2:
		return
	var r := _bar_rect()
	if event is InputEventMouseMotion:
		_hover_x = (event as InputEventMouseMotion).position.x
		if _dragging:
			_drag_t = x_to_t(_hover_x - r.position.x, r.size.x, span[0], span[1])
		accept_event()
	elif event is InputEventMouseButton and (event as InputEventMouseButton).button_index == MOUSE_BUTTON_LEFT:
		var mb := event as InputEventMouseButton
		if mb.pressed:
			_dragging = true
			_drag_t = x_to_t(mb.position.x - r.position.x, r.size.x, span[0], span[1])
			_seek_timer = 0.0
		elif not mb.pressed and _dragging:
			_dragging = false
			if not is_nan(_drag_t):
				link.send_command("seek", {"t": _drag_t})
				view.sim_t = _drag_t # Until the next frame confirms it.
			_drag_t = NAN
		accept_event()


func _notification(what: int) -> void:
	if what == NOTIFICATION_MOUSE_EXIT:
		_hover_x = -1.0


func _unhandled_input(event: InputEvent) -> void:
	if not interactive or link == null or not (event is InputEventKey) or not event.pressed or event.echo:
		return
	var k := event as InputEventKey
	match k.keycode:
		KEY_X:
			jump(link.run_events, "t", true, k.shift_pressed)
		KEY_Z:
			jump(link.run_events, "t", false, k.shift_pressed)
		KEY_M:
			jump(link.run_los, "t0", not k.shift_pressed, false)
		_:
			return
	get_viewport().set_input_as_handled()


## Seeks to just before the next (or previous) event; says what it found.
func jump(events: Array, key: String, forward: bool, warn_only: bool) -> void:
	var span := _span()
	if span.size() != 2:
		return
	var what := "loss of separation" if key == "t0" else ("warning" if warn_only else "event")
	if key == "t0" and link.has_event_list and link.run_los.is_empty():
		_set_note("this run has no loss-of-separation list (only sim-plant runs write one)")
		return
	var j := jump_target(times_of(events, key, warn_only), view.sim_t, forward, span[0], span[1])
	if is_nan(j[0]):
		_set_note("no %s %s" % [what, "after this" if forward else "before this"])
		return
	link.send_command("seek", {"t": j[0]})
	view.sim_t = j[0]
	var e := event_near(events, j[1], 0.01)
	var text := str(e.get("text", "")) if key == "t" else "vehicles %s and %s" % [str(e.get("a", "?")), str(e.get("b", "?"))]
	_set_note("%s %s at %s: %s" % ["next" if forward else "previous", what, clock_text(j[1] - span[0]), text])


func _set_note(text: String) -> void:
	_note = text
	_note_timer = 6.0
