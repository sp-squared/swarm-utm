extends CanvasLayer
## On-screen stats, location readout and data attribution.

var streamer: TerrainStreamer
var camera: FlyCamera
var config: TerrainConfig
var swarm: SwarmView
var swarm_link: SwarmLink
var swarm_layers: SwarmLayers
var splats: Array = []

var _label: Label
var _attribution: Label
var _timer := 0.0


## Shows or hides the stats text (the recorder hides it for a clean video).
func set_stats_visible(on: bool) -> void:
	_label.visible = on


func _ready() -> void:
	_label = Label.new()
	_label.position = Vector2(12, 10)
	_label.add_theme_color_override("font_outline_color", Color.BLACK)
	_label.add_theme_constant_override("outline_size", 4)
	add_child(_label)
	_attribution = Label.new()
	_attribution.anchor_top = 1.0
	_attribution.anchor_bottom = 1.0
	_attribution.offset_top = -30
	_attribution.offset_left = 12
	_attribution.add_theme_font_size_override("font_size", 12)
	_attribution.add_theme_color_override("font_outline_color", Color.BLACK)
	_attribution.add_theme_constant_override("outline_size", 3)
	add_child(_attribution)


func _process(delta: float) -> void:
	_timer -= delta
	if _timer > 0.0 or streamer == null or camera == null:
		return
	_timer = 0.25
	var s := streamer.stats
	var f := streamer.fetcher.stats
	var ll := streamer.frame.local_to_lonlat(camera.global_position)
	var agl := camera.height_above_ground()
	_label.text = "\n".join([
		"%s   FPS %d%s" % [config.location_name, Engine.get_frames_per_second(),
				"" if config.preset.is_empty() else "   preset %s" % config.preset],
		"Camera  %.5f, %.5f   alt %.0f m   above ground %s" % [ll[1], ll[0], camera.global_position.y,
				"?" if is_nan(agl) else "%.0f m" % agl],
		"Tiles  visible %d (1 m detail %d, sharp imagery %d)   loaded %d   building %d   waiting %d   failed %d   collision %d" % [
				s["visible"], s["visible_detail"], s["visible_imagery_detail"], s["ready"], s["building"],
				s["requested"], s["failed"], s["colliders"]],
		"Network  queued %d   in flight %d   downloaded %d (%.1f MB)   cache hits %d" % [
				streamer.fetcher.queued_count(), streamer.fetcher.inflight_count(), f["responses_ok"],
				f["bytes_downloaded"] / 1048576.0, f["cache_hits"]],
		"Right mouse / Tab: look   WASD QE: move   Shift: fast   Wheel: speed   K: orbit the point you look at",
	])
	if not splats.is_empty():
		var shown := 0
		var points := 0
		for gs: GeoSplat in splats:
			if gs.splat != null:
				shown += 1
				points += gs.point_count()
		_label.text += "\nSplats  %d of %d placed   %.2f M gaussians" % [shown, splats.size(), points / 1e6]
	if swarm != null:
		var lines := PackedStringArray([
			"Swarm  %s   %s   t %.1f s   %s x%s   drones %d   not conforming %d   intent boxes %d   %s" % [
				swarm_link.state_text(), swarm_link.url, swarm.sim_t, "playing" if swarm.playing else "paused",
				str(snappedf(swarm.speed, 0.01)), swarm.drone_count(), swarm.nonconforming_count(), swarm.box_count(),
				swarm.following_text()],
			"P play/pause   R restart   , . seek 30 s   [ ] speed   F follow drone   B boxes   T trails   L labels   N predictions (%d)   O buildings (%d)" % [
				swarm.predicted_count, swarm_layers.building_count() if swarm_layers != null else 0],
			"Timeline (replay): click or drag to seek   X / Z next / previous event (Shift: warnings only)   M / Shift+M next / previous loss of separation",
		])
		if swarm_layers != null:
			lines.append_array(PackedStringArray(swarm_layers.legend))
		lines.append_array(PackedStringArray(swarm.recent_events))
		_label.text += "\n" + "\n".join(lines)
	var parts := ["Terrain: AWS Terrain Tiles. 3DEP, GMTED2010 and SRTM data courtesy of the U.S. Geological Survey (full list in ATTRIBUTION.md)"]
	if config.has_detail():
		parts.append("1 m terrain: USGS 3DEP")
	if config.has_imagery_detail():
		parts.append("Sharp imagery: USGS NAIP")
	if not config.imagery_url.is_empty():
		parts.append("Imagery: USGS The National Map")
	if swarm_layers != null and swarm_layers.building_count() > 0:
		parts.append("Buildings: OpenStreetMap contributors")
	_attribution.text = "   ".join(parts)
