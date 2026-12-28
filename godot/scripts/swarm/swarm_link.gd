class_name SwarmLink
extends Node
## WebSocket client for the swarm-utm viewer feed (swarm_sim/cesium/server.py):
## the same stream the CesiumJS page reads, from `scripts/cesium_view.py`
## (replay) or `run_twin.py --cesium` (live).
##
## Server -> client: hello (once), buildings (once, after hello), frame (every
## tick), boxes (about 1 Hz), clock (replay only), layers (GIS, with --gis). Client -> server (replay only):
## {"cmd": "play" | "pause" | "seek" | "speed" | "restart", "t": s, "speed": x}.
##
## load_world() gives the same hello and buildings messages from a world's
## airspace.json (scripts/osm_to_world.py), so the buildings, hubs and no-fly
## volumes show without a feed. A feed that connects later replaces them.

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
## airspace.json shown while no feed is connected, or "".
var world_file := ""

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
	var world := " (showing world file)" if str(hello.get("mode", "")) == "world" else ""
	if not _started:
		return "world file, no feed" if not world.is_empty() else "off"
	match _state:
		WebSocketPeer.STATE_CONNECTING: return "connecting" + world
		WebSocketPeer.STATE_OPEN: return "connected"
		WebSocketPeer.STATE_CLOSING: return "closing"
	return "not connected" + world


## Shows a world without a feed: reads its airspace.json and emits hello and
## buildings as the server would. False (and nothing changes) if unreadable.
func load_world(path: String) -> bool:
	if not FileAccess.file_exists(path):
		return false
	var parsed: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not parsed is Dictionary or not (parsed as Dictionary).has("origin"):
		push_warning("SwarmLink: %s is not a swarm-utm airspace.json" % path)
		return false
	var msgs := world_messages(parsed)
	world_file = path
	hello = msgs[0]
	buildings = {}
	layers.clear()
	hello_received.emit(hello)
	buildings = msgs[1]
	buildings_received.emit(buildings)
	return true


## [hello, buildings] for an airspace.json dictionary, in the server's format
## (swarm_sim/cesium/protocol.py), with mode "world".
static func world_messages(air: Dictionary) -> Array[Dictionary]:
	var ceiling := float(air.get("ceiling_m", 120.0))
	var hubs: Array = []
	for h: Dictionary in air.get("hubs", []):
		hubs.append({"name": str(h.get("name", "hub")), "x": float(h.get("x", 0.0)), "y": float(h.get("y", 0.0)),
				"z": float(h.get("elevation", 0.0)), "pads": hub_pads(h)})
	var no_fly: Array = []
	for n: Dictionary in air.get("no_fly", []):
		no_fly.append({"id": n.get("osm_id", 0), "polygon": open_ring(n.get("polygon", [])),
				"floor": float(n.get("floor", 0.0)), "ceiling": minf(float(n.get("ceiling", 1e9)), ceiling),
				"reason": str(n.get("reason", ""))})
	var o: Dictionary = air.get("origin", {})
	var hello_msg := {"type": "hello", "world": str(air.get("name", "world")),
			"origin": {"lat": float(o.get("lat", 0.0)), "lon": float(o.get("lon", 0.0))}, "ceiling_m": ceiling,
			"bounds_m": air.get("bounds", [-500, -500, 500, 500]), "mode": "world", "fps": 0.0, "span": [0.0, 0.0],
			"hubs": hubs, "no_fly": no_fly}
	var b: Array = []
	for bl: Dictionary in air.get("buildings", []):
		b.append({"id": bl.get("osm_id", 0), "ring": open_ring(bl.get("polygon", [])),
				"base": float(bl.get("min_height", 0.0)), "top": float(bl.get("height", 0.0)),
				"src": str(bl.get("height_source", "default"))})
	return [hello_msg, {"type": "buildings", "b": b}]


## A closed ring ([..., first]) without its repeated last point.
static func open_ring(ring: Array) -> Array:
	if ring.size() > 1 and ring[0] is Array and ring[-1] is Array:
		var a: Array = ring[0]
		var z: Array = ring[-1]
		if is_equal_approx(float(a[0]), float(z[0])) and is_equal_approx(float(a[1]), float(z[1])):
			return ring.slice(0, ring.size() - 1)
	return ring


## Pad centres of a hub, as swarm_sim.osm.Hub.pad_positions: a square-ish grid.
static func hub_pads(h: Dictionary) -> Array:
	var n := maxi(1, int(h.get("pads", 4)))
	var sp := float(h.get("pad_spacing_m", 8.0))
	var cols := int(ceil(sqrt(float(n))))
	var rows := int(ceil(float(n) / cols))
	var x := float(h.get("x", 0.0))
	var y := float(h.get("y", 0.0))
	var out: Array = []
	for k in n:
		var r := floori(float(k) / cols)
		var c := k % cols
		out.append([x + (c - (cols - 1) / 2.0) * sp, y + (r - (rows - 1) / 2.0) * sp])
	return out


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
