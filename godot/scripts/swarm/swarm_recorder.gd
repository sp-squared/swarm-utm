class_name SwarmRecorder
extends Node
## Records a replay to a video file with Godot's Movie Maker mode:
##   godot --path . --write-movie run.avi -- --swarm [--record-from=S] [--record-to=S] [--record-speed=X]
## (or the editor's Movie Maker button with the same user arguments). Godot
## then renders every frame at a fixed rate (editor/movie_writer/fps, 60 by
## default, or --fixed-fps) however slowly the machine draws it, so a weak GPU
## gives a smooth video, only slower to make.
##
## The server's replay clock runs on wall time, so the recorder takes it over:
## it pauses the replay and, for each video frame, seeks to the frame's sim
## time and waits until the server has sent that frame. The video's clock does
## not move while it waits. Events are added to the on-screen log from the
## run's event list (a seek skips the frame's own events).
##
## Before the first recorded frame it waits for the terrain under the camera to
## load (at most LOAD_TIMEOUT_S of wall time); those frames show a loading card
## and are counted in the log, so they can be trimmed (docs/godot.md).
## When the end is reached it quits, which closes the video file.

const LOAD_TIMEOUT_S := 90.0
const QUIET_S := 1.5
## Wall time per loading frame, so the loading card stays short in the video.
const LOAD_FRAME_MS := 50
const FRAME_TIMEOUT_MS := 5000

enum Phase { WAIT_HELLO, LOAD, RECORD, DONE }

var link: SwarmLink
var view: SwarmView
var streamer: TerrainStreamer
var timeline: SwarmTimeline
var hud: CanvasLayer
## Sim seconds of the run to record: from (NAN = start of the replay) to (NAN = end).
var from_t := NAN
var to_t := NAN
## Sim seconds per video second.
var speed := 1.0
## Keep the stats text in the video (the timeline and attribution always show).
var keep_hud := false

var phase := Phase.WAIT_HELLO
var sim_t := 0.0
var end_t := 0.0
var frames := 0
var loading_frames := 0
var missed_frames := 0
var _load_start_ms := 0
var _quiet := 0.0
var _card: ColorRect
var _card_label: Label


## Movie Maker's output file, or "" when Godot was not started in Movie Maker mode.
static func movie_path() -> String:
	return Engine.get_write_movie_path()


## [start, end] to record, from the replay span and the --record-from/--record-to options.
static func record_range(span: PackedFloat64Array, p_from: float, p_to: float) -> PackedFloat64Array:
	var a := span[0] if is_nan(p_from) else clampf(p_from, span[0], span[1])
	var b := span[1] if is_nan(p_to) else clampf(p_to, span[0], span[1])
	return PackedFloat64Array([a, maxf(a, b)])


## The sim time of the next video frame, rounded as the server rounds its clock.
static func next_time(t: float, delta: float, p_speed: float) -> float:
	return snappedf(t + delta * p_speed, 0.001)


## Events in (a, b] from a sorted event list.
static func events_between(events: Array, a: float, b: float) -> Array:
	var out: Array = []
	for e: Variant in events:
		var t := float((e as Dictionary).get("t", 0.0))
		if t > b:
			break
		if t > a:
			out.append(e)
	return out


func setup(p_link: SwarmLink, p_view: SwarmView, p_streamer: TerrainStreamer, p_timeline: SwarmTimeline,
		p_hud: CanvasLayer) -> void:
	link = p_link
	view = p_view
	streamer = p_streamer
	timeline = p_timeline
	hud = p_hud
	view.set_process_unhandled_input(false) # The recorder owns the replay clock.
	if timeline != null:
		timeline.interactive = false
	_card = ColorRect.new()
	_card.color = Color(0.05, 0.06, 0.08)
	_card.set_anchors_preset(Control.PRESET_FULL_RECT)
	_card.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_card_label = Label.new()
	_card_label.set_anchors_preset(Control.PRESET_FULL_RECT)
	_card_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
	_card_label.vertical_alignment = VERTICAL_ALIGNMENT_CENTER
	_card_label.add_theme_font_size_override("font_size", 22)
	_card_label.text = "Waiting for the replay feed..."
	_card.add_child(_card_label)
	hud.add_child(_card)
	print("[record] Movie Maker -> %s, speed x%s" % [movie_path(), str(speed)])


func _process(delta: float) -> void:
	match phase:
		Phase.WAIT_HELLO:
			loading_frames += 1
			OS.delay_msec(LOAD_FRAME_MS)
			if link.hello.is_empty() or str(link.hello.get("mode", "")) == "world":
				if Time.get_ticks_msec() > LOAD_TIMEOUT_S * 1000.0:
					_fail("no replay feed at %s" % link.url)
				return
			var span := SwarmTimeline.span_of(link.hello)
			if span.size() != 2:
				_fail("recording needs a replay feed (scripts/cesium_view.py), not %s mode" % str(link.hello.get("mode", "?")))
				return
			var r := record_range(span, from_t, to_t)
			sim_t = r[0]
			end_t = r[1]
			link.send_command("pause")
			link.send_command("seek", {"t": sim_t})
			_load_start_ms = Time.get_ticks_msec()
			_card_label.text = "Loading %s for recording..." % str(link.hello.get("world", ""))
			phase = Phase.LOAD
		Phase.LOAD:
			loading_frames += 1
			OS.delay_msec(LOAD_FRAME_MS)
			var busy := streamer.fetcher.queued_count() + streamer.fetcher.inflight_count() + int(streamer.stats["building"])
			var at_start := absf(view.sim_t - sim_t) < 1e-3
			_quiet = _quiet + LOAD_FRAME_MS / 1000.0 if busy == 0 and at_start and view.drone_count() > 0 else 0.0
			var waited := (Time.get_ticks_msec() - _load_start_ms) / 1000.0
			if _quiet < QUIET_S and waited < LOAD_TIMEOUT_S:
				if not at_start:
					link.send_command("seek", {"t": sim_t}) # The pause may have landed after the seek.
				return
			if not link.wait_for_frame(sim_t, FRAME_TIMEOUT_MS):
				_fail("the replay did not send the frame at %.3f s" % sim_t)
				return
			_card.visible = false
			if not keep_hud and hud.has_method("set_stats_visible"):
				hud.call("set_stats_visible", false)
			print("[record] recording %.1f-%.1f s of sim time; the first %d frames (%.2f s of video) are the loading card" % [
					sim_t, end_t, loading_frames, loading_frames * delta])
			print("[record] to cut it and make an MP4: ffmpeg -ss %.3f -i \"%s\" -c:v libx264 -pix_fmt yuv420p -an out.mp4" % [
					loading_frames * delta, movie_path()])
			phase = Phase.RECORD
		Phase.RECORD:
			frames += 1
			if sim_t >= end_t - 1e-6:
				_finish()
				return
			var t := minf(next_time(sim_t, delta, speed), end_t)
			link.send_command("seek", {"t": t})
			if not link.wait_for_frame(t, FRAME_TIMEOUT_MS):
				missed_frames += 1
				if missed_frames > 10:
					_fail("the replay stopped answering at %.3f s" % t)
					return
			for e: Variant in events_between(link.run_events, sim_t, t):
				view.add_event(e)
			sim_t = t


func _finish() -> void:
	phase = Phase.DONE
	print("[record] wrote %d frames (%d loading + %d recorded, %d late) to %s" % [loading_frames + frames,
			loading_frames, frames, missed_frames, movie_path()])
	print("[record] RESULT PASS")
	get_tree().quit(0)


func _fail(why: String) -> void:
	phase = Phase.DONE
	printerr("[record] " + why)
	print("[record] RESULT FAIL")
	get_tree().quit(1)
