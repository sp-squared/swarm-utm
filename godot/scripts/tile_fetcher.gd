class_name TileFetcher
extends Node
## Prioritized tile downloader with a disk cache in front of it.
## Templates that are local paths (res://, user://, absolute) are read from
## disk instead, without the cache; a missing file fails with code 404.
##
## Call begin_pass() once per streaming update, then request() for every tile
## you still want. Queued (not yet sent) requests that were not renewed in the
## last two passes are dropped, so flying away cancels stale work.

signal fetched(layer: String, key: int, bytes: PackedByteArray, from_cache: bool)
signal failed(layer: String, key: int, http_code: int)

var cache: TileCache
var url_templates := {} ## layer -> URL template with {z} {x} {y}
var max_concurrent := 6
var user_agent := "GodotTerrainStarter/0.1"
var offline := false
var proxy: Array = [] ## [host, port] or []
var timeout_s := 20.0
## Cache reads delivered per frame (keeps a warm start from stalling a frame).
var cache_reads_per_frame := 24

var stats := {
	"requests_sent": 0,
	"responses_ok": 0,
	"failures": 0,
	"cache_hits": 0,
	"bytes_downloaded": 0,
	"dropped_stale": 0,
	"local_reads": 0,
}

var _pass := 0
var _queued := {} ## id -> Job
var _cache_hits: Array[Job] = []
var _cache_hit_ids := {}
var _local: Array[Job] = []
var _local_ids := {}
var _inflight := {} ## id -> Job
var _free: Array[HTTPRequest] = []


class Job:
	var id: String
	var layer: String
	var key: int
	var priority: float
	var pass_id: int


func setup(p_cache: TileCache, templates: Dictionary, p_max_concurrent: int, p_user_agent: String,
		p_offline: bool, p_proxy: Array) -> void:
	cache = p_cache
	url_templates = templates
	max_concurrent = p_max_concurrent
	user_agent = p_user_agent
	offline = p_offline
	proxy = p_proxy
	for i in max_concurrent:
		var req := HTTPRequest.new()
		req.use_threads = true
		req.timeout = timeout_s
		req.accept_gzip = true
		if proxy.size() == 2:
			req.set_https_proxy(proxy[0], proxy[1])
		add_child(req)
		req.request_completed.connect(_on_request_completed.bind(req))
		_free.append(req)


func begin_pass() -> void:
	_pass += 1


func queued_count() -> int:
	return _queued.size() + _cache_hits.size() + _local.size()


func inflight_count() -> int:
	return _inflight.size()


func is_pending(layer: String, key: int) -> bool:
	var id := _id(layer, key)
	return _queued.has(id) or _inflight.has(id) or _cache_hit_ids.has(id) or _local_ids.has(id)


## Lower priority = sooner.
func request(layer: String, key: int, priority: float) -> void:
	var id := _id(layer, key)
	if _inflight.has(id) or _cache_hit_ids.has(id) or _local_ids.has(id):
		return
	var job: Job = _queued.get(id)
	if job != null:
		job.priority = priority
		job.pass_id = _pass
		return
	job = Job.new()
	job.id = id
	job.layer = layer
	job.key = key
	job.priority = priority
	job.pass_id = _pass
	var template := str(url_templates.get(layer, ""))
	if TerrainConfig.is_local_url(template):
		_local.append(job)
		_local_ids[id] = true
	elif cache != null and cache.has(layer, key):
		_cache_hits.append(job)
		_cache_hit_ids[id] = true
	elif offline or not url_templates.has(layer) or str(url_templates[layer]).is_empty():
		_fail_later.call_deferred(layer, key, 0)
	else:
		_queued[id] = job


func _fail_later(layer: String, key: int, code: int) -> void:
	stats["failures"] += 1
	failed.emit(layer, key, code)


func _process(_delta: float) -> void:
	# 1. Disk cache hits.
	var n := mini(cache_reads_per_frame, _cache_hits.size())
	for i in n:
		var job: Job = _cache_hits.pop_front()
		_cache_hit_ids.erase(job.id)
		var bytes := cache.read(job.layer, job.key)
		if bytes.is_empty():
			_queued[job.id] = job # Cache file vanished: fetch it instead.
			continue
		stats["cache_hits"] += 1
		fetched.emit(job.layer, job.key, bytes, true)

	# 1b. Local files (same per-frame budget as cache hits).
	n = mini(cache_reads_per_frame, _local.size())
	for i in n:
		var job: Job = _local.pop_front()
		_local_ids.erase(job.id)
		var path := Geo.format_url(url_templates[job.layer], job.key)
		if not FileAccess.file_exists(path):
			_fail_later(job.layer, job.key, 404)
			continue
		var bytes := FileAccess.get_file_as_bytes(path)
		if bytes.is_empty():
			_fail_later(job.layer, job.key, 404)
			continue
		stats["local_reads"] += 1
		fetched.emit(job.layer, job.key, bytes, true)

	# 2. Drop stale queued jobs.
	if not _queued.is_empty():
		var stale: Array[String] = []
		for id: String in _queued:
			var job: Job = _queued[id]
			if job.pass_id < _pass - 1:
				stale.append(id)
		for id in stale:
			_queued.erase(id)
		stats["dropped_stale"] += stale.size()

	# 3. Send the most urgent queued jobs.
	if _free.is_empty() or _queued.is_empty():
		return
	var jobs: Array = _queued.values()
	jobs.sort_custom(func(a: Job, b: Job) -> bool: return a.priority < b.priority)
	for job: Job in jobs:
		if _free.is_empty():
			break
		_send(job)


func _send(job: Job) -> void:
	var req: HTTPRequest = _free.pop_back()
	_queued.erase(job.id)
	var url := Geo.format_url(url_templates[job.layer], job.key)
	req.set_meta("job", job)
	var err := req.request(url, PackedStringArray(["User-Agent: " + user_agent]))
	if err != OK:
		req.remove_meta("job")
		_free.append(req)
		_fail_later.call_deferred(job.layer, job.key, -err)
		return
	_inflight[job.id] = job
	stats["requests_sent"] += 1


func _on_request_completed(result: int, code: int, _headers: PackedStringArray, body: PackedByteArray,
		req: HTTPRequest) -> void:
	var job: Job = req.get_meta("job")
	req.remove_meta("job")
	_free.append(req)
	_inflight.erase(job.id)
	if result == HTTPRequest.RESULT_SUCCESS and code == 200 and not body.is_empty():
		stats["responses_ok"] += 1
		stats["bytes_downloaded"] += body.size()
		if cache != null:
			cache.write(job.layer, job.key, body)
		fetched.emit(job.layer, job.key, body, false)
	else:
		stats["failures"] += 1
		failed.emit(job.layer, job.key, code if code != 0 else -result)


static func _id(layer: String, key: int) -> String:
	return layer + ":" + str(key)
