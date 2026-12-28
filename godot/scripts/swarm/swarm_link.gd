class_name SwarmLink
extends Node
## WebSocket client for the swarm-utm viewer feed (swarm_sim/cesium/server.py):
## the same stream the CesiumJS page reads, from `scripts/cesium_view.py`
## (replay) or `run_twin.py --cesium` (live).
##
## Server -> client: hello (once), buildings (once, after hello), frame (every
## tick), boxes (about 1 Hz), clock (replay only), layers (GIS, with --gis). Client -> server (replay only):
## {"cmd": "play" | "pause" | "seek" | "speed" | "restart", "t": s, "speed": x}.

signal connected
signal disconnected
signal hello_received(msg: Dictionary)
signal frame_received(msg: Dictionary)
signal boxes_received(msg: Dictionary)
signal clock_received(msg: Dictionary)
signal layers_received(msg: Dictionary)
signal buildings_received(msg: Dictionary)

var url := "ws://127.0.0.1:8765"
## Seconds between reconnect attempts (0 = never reconnect).
var reconnect_s := 2.0

var stats := {"messages": 0, "frames": 0, "boxes": 0, "bad": 0, "connects": 0}
var hello: Dictionary = {}
var buildings: Dictionary = {}
var layers: Array[Dictionary] = []

var _ws := WebSocketPeer.new()
var _state := WebSocketPeer.STATE_CLOSED
var _retry_in := 0.0
var _started := false


func start(p_url: String) -> void:
	url = p_url
	_started = true
	_open()


func is_open() -> bool:
	return _state == WebSocketPeer.STATE_OPEN


func state_text() -> String:
	match _state:
		WebSocketPeer.STATE_CONNECTING: return "connecting"
		WebSocketPeer.STATE_OPEN: return "connected"
		WebSocketPeer.STATE_CLOSING: return "closing"
	return "not connected"


func _open() -> void:
	_ws = WebSocketPeer.new()
	# Frames are small, but hello and GIS layers can be large.
	_ws.inbound_buffer_size = 8 * 1024 * 1024
	_ws.max_queued_packets = 4096
	var err := _ws.connect_to_url(url)
	if err != OK:
		push_warning("SwarmLink: cannot connect to %s (error %d)" % [url, err])
		_retry_in = reconnect_s
	_state = _ws.get_ready_state()


func _process(delta: float) -> void:
	if not _started:
		return
	_ws.poll()
	var st := _ws.get_ready_state()
	if st != _state:
		var was := _state
		_state = st
		if st == WebSocketPeer.STATE_OPEN:
			stats["connects"] += 1
			connected.emit()
		elif st == WebSocketPeer.STATE_CLOSED and was != WebSocketPeer.STATE_CLOSED:
			disconnected.emit()
			_retry_in = reconnect_s
	if st == WebSocketPeer.STATE_OPEN:
		# Keep only the newest frame per poll: the server sends at a fixed rate
		# and a slow frame here should not build a backlog.
		var newest_frame: Dictionary = {}
		var events: Array = []
		while _ws.get_available_packet_count() > 0:
			var text := _ws.get_packet().get_string_from_utf8()
			var msg: Variant = JSON.parse_string(text)
			if typeof(msg) != TYPE_DICTIONARY:
				stats["bad"] += 1
				continue
			stats["messages"] += 1
			var d: Dictionary = msg
			match str(d.get("type", "")):
				"hello":
					hello = d
					buildings = {}
					layers.clear()
					hello_received.emit(d)
				"frame":
					stats["frames"] += 1
					newest_frame = d
					var ev: Variant = d.get("ev", [])
					if ev is Array:
						events.append_array(ev)
				"boxes":
					stats["boxes"] += 1
					boxes_received.emit(d)
				"clock":
					clock_received.emit(d)
				"layers":
					layers.append(d)
					layers_received.emit(d)
				"buildings":
					buildings = d
					buildings_received.emit(d)
				_:
					stats["bad"] += 1
		if not newest_frame.is_empty():
			newest_frame["ev"] = events # Events from frames that were skipped too.
			frame_received.emit(newest_frame)
	elif st == WebSocketPeer.STATE_CLOSED and reconnect_s > 0.0:
		_retry_in -= delta
		if _retry_in <= 0.0:
			_open()


## Replay controls. Live servers ignore them.
func send_command(cmd: String, extra: Dictionary = {}) -> void:
	if not is_open():
		return
	var d := {"cmd": cmd}
	d.merge(extra)
	_ws.send_text(JSON.stringify(d))


func _exit_tree() -> void:
	if _state == WebSocketPeer.STATE_OPEN:
		_ws.close()
