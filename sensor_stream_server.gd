class_name SensorStreamServer
extends Node
## Streams rendered camera images (RGB and linear depth) to TCP clients using frame stream
## v0 (docs/PROTOCOL.md), without stalling the renderer.
##
## Usage:
##     var server := SensorStreamServer.new()
##     add_child(server)
##     server.add_color_stream(0, left_viewport)
##     server.add_color_stream(1, right_viewport)
##     server.add_depth_stream(2, left_viewport)
##     # every frame, after moving the cameras to the pose this frame shows:
##     server.capture(seq, sim_time)
##
## How a frame gets out: capture() marks the current frame. While that frame is being
## drawn, right after the streamed cameras have rendered, the RGB viewports are packed to
## RGB8 by a compute shader and every stream is read back with
## RenderingDevice.buffer_get_data_async. The bytes arrive when the GPU fence for the
## frame is next checked (one frame later), already in wire format, and go to one sender
## thread per client. The main thread never waits for the GPU or the network.
##
## "Right after the cameras rendered" is a 2x2 SubViewport with an empty world that the
## server keeps as the newest viewport, so Godot renders it after the streamed ones; a
## CompositorEffect on its camera issues the readbacks. Each streamed camera carries a
## marker effect, so the server can tell whether a camera really rendered in this frame
## before stamping its image. If the hook didn't run in time, the readbacks are issued
## after the frame instead, which is always correct, just a frame slower.
##
## Needs the Forward+ or Mobile renderer. On Compatibility, RGB falls back to a
## synchronous (slow) readback and depth is unavailable.

signal client_connected(address: String)
signal client_disconnected(address: String)

const ColorPacker := preload("res://addons/sensor_stream/color_packer.gd")
const LinearDepthEffect := preload("res://addons/sensor_stream/linear_depth_effect.gd")
const ClientSender := preload("res://addons/sensor_stream/client_sender.gd")
const RenderHookEffect := preload("res://addons/sensor_stream/render_hook_effect.gd")

const MAGIC := "WFRM"
const VERSION := 0
const FORMAT_RGB8 := 0
const FORMAT_DEPTH_F32 := 1
## Jobs whose readbacks haven't all arrived after this many newer captures are abandoned.
const MAX_JOBS_IN_FLIGHT := 8

enum Kind { COLOR, DEPTH }

@export var port: int = 9200
## "*" listens on all interfaces, which Docker containers need to reach the host.
@export var bind_address: String = "*"
@export var enabled: bool = true
## Skip the GPU readback entirely while no client is connected.
@export var idle_without_clients: bool = true
## Calls to capture() with the same seq as the last captured frame are ignored, so a
## renderer running faster than its pose source streams each pose once.
@export var skip_repeated_seq: bool = true
## Capture every frame without anyone calling capture(): seq counts captured frames and
## sim_time is seconds since the server started. For projects with no external clock.
@export var auto_capture: bool = false
## Rate limit for auto_capture. 0 = every rendered frame.
@export var auto_capture_hz: float = 30.0
## Godot stops drawing while its window is minimized, or on macOS completely covered by
## other windows, which freezes the streamed viewports too. With this on, the server draws
## those frames itself (without presenting) while a client is connected.
@export var draw_while_hidden: bool = true

var _streams := {}   # stream_id -> {kind, viewport, camera, effect}
var _markers := {}   # camera instance id -> marker RenderHookEffect
var _flush_vp: SubViewport
var _tcp := TCPServer.new()
var _clients: Array = []
var _clients_mutex := Mutex.new()
var _packer: ColorPacker
var _has_rd := false

var _pending_capture := false
var _pending_seq := 0
var _pending_time := 0.0
var _last_seq := -1
var _pending_sync := []    # [job_id, requests] on the Compatibility renderer

var _jobs := {}            # job id -> {seq, frame, expected, parts: {stream_id: [header, payload]}}
var _jobs_mutex := Mutex.new()
var _next_job := 0
var _auto_seq := 0
var _auto_t0_usec := 0
var _auto_next_usec := 0
var _hidden_draw_queued := false
var _hidden_step := 0.0

# Render thread only.
var _rt_job_id := -1
var _rt_requests := []
var _rt_camera_job := {}   # camera instance id -> job id armed when it last rendered

var _stat_captures := 0
var _stat_late := 0
var _stat_sets := 0
var _stat_abandoned := 0
var _stat_latency_frames_sum := 0
var _stat_main_usec_sum := 0
var _stat_main_samples := 0


func _ready() -> void:
	_has_rd = RenderingServer.get_rendering_device() != null
	if _has_rd:
		_packer = ColorPacker.new()
		RenderingServer.call_on_render_thread(_packer.setup)
	else:
		push_warning("[sensor_stream] no RenderingDevice (Compatibility renderer, or headless): RGB uses slow synchronous readback, depth is disabled")
	var err := _tcp.listen(port, bind_address)
	if err != OK:
		push_error("[sensor_stream] could not listen on %s:%d (error %d)" % [bind_address, port, err])
	else:
		print("[sensor_stream] frame stream v0 on tcp://%s:%d" % [bind_address, port])
	RenderingServer.frame_pre_draw.connect(_on_frame_pre_draw)
	RenderingServer.frame_post_draw.connect(_on_frame_post_draw)
	_auto_t0_usec = Time.get_ticks_usec()
	if _has_rd:
		_build_flush_viewport()


func _exit_tree() -> void:
	if RenderingServer.frame_pre_draw.is_connected(_on_frame_pre_draw):
		RenderingServer.frame_pre_draw.disconnect(_on_frame_pre_draw)
	if RenderingServer.frame_post_draw.is_connected(_on_frame_post_draw):
		RenderingServer.frame_post_draw.disconnect(_on_frame_post_draw)
	_clients_mutex.lock()
	var clients := _clients.duplicate()
	_clients.clear()
	_clients_mutex.unlock()
	for c in clients:
		c.stop()
	_tcp.stop()
	if _packer != null:
		var packer := _packer
		RenderingServer.call_on_render_thread(packer.free_resources)
	for sid in _streams.keys():
		remove_stream(sid)


## Streams the colour output of `viewport` as RGB8. `camera` supplies the intrinsics and
## defaults to the viewport's active Camera3D.
func add_color_stream(stream_id: int, viewport: Viewport, camera: Camera3D = null) -> void:
	_add_stream(stream_id, Kind.COLOR, viewport, camera)


## Streams linear depth (metres along the optical axis) of what `camera` renders into
## `viewport`, registered to and the same size as that viewport's colour image. Adds a
## CompositorEffect to the camera, after any effects it already has.
func add_depth_stream(stream_id: int, viewport: Viewport, camera: Camera3D = null) -> void:
	if not _has_rd:
		push_warning("[sensor_stream] depth stream %d needs Forward+ or Mobile; ignored" % stream_id)
		return
	_add_stream(stream_id, Kind.DEPTH, viewport, camera)


func remove_stream(stream_id: int) -> void:
	var s: Dictionary = _streams.get(stream_id, {})
	if s.is_empty():
		return
	_streams.erase(stream_id)
	if not is_instance_valid(s.camera):
		return
	_remove_effect(s.camera, s.effect)
	var cam_id: int = s.camera.get_instance_id()
	for other: Dictionary in _streams.values():
		if other.camera == s.camera:
			return
	_remove_effect(s.camera, _markers.get(cam_id))
	_markers.erase(cam_id)


## Marks the frame being rendered now for streaming, stamped with `seq` and `sim_time`.
## Call it once per frame after the scene (camera poses) for this frame is final.
func capture(seq: int, sim_time: float) -> void:
	seq = seq & 0xFFFFFFFF
	if skip_repeated_seq and seq == _last_seq:
		return
	_pending_capture = true
	_pending_seq = seq
	_pending_time = sim_time


func get_client_count() -> int:
	_clients_mutex.lock()
	var n := 0
	for c in _clients:
		if c.alive:
			n += 1
	_clients_mutex.unlock()
	return n


## Counters for monitoring and benchmarks.
func get_stats() -> Dictionary:
	_clients_mutex.lock()
	var clients := []
	for c in _clients:
		clients.append({address = c.address, sets_sent = c.sets_sent,
			sets_dropped = c.sets_dropped, bytes_sent = c.bytes_sent})
	_clients_mutex.unlock()
	return {
		captures = _stat_captures,
		captures_issued_late = _stat_late,
		sets_completed = _stat_sets,
		sets_abandoned = _stat_abandoned,
		mean_readback_latency_frames = float(_stat_latency_frames_sum) / maxi(_stat_sets, 1),
		mean_main_thread_usec = float(_stat_main_usec_sum) / maxi(_stat_main_samples, 1),
		clients = clients,
	}


func _add_stream(stream_id: int, kind: Kind, viewport: Viewport, camera: Camera3D) -> void:
	assert(stream_id >= 0 and stream_id <= 0xFFFF)
	if camera == null:
		camera = viewport.get_camera_3d()
	if camera == null:
		push_error("[sensor_stream] stream %d: viewport has no Camera3D" % stream_id)
		return
	if camera.projection != Camera3D.PROJECTION_PERSPECTIVE:
		push_warning("[sensor_stream] stream %d: only perspective cameras have pinhole intrinsics; the header's will be wrong" % stream_id)
	remove_stream(stream_id)
	var effect: CompositorEffect = null
	if kind == Kind.DEPTH:
		effect = LinearDepthEffect.new()
		_append_effect(camera, effect)
	var cam_id := camera.get_instance_id()
	if _has_rd and not _markers.has(cam_id):
		var marker := RenderHookEffect.new(_on_camera_rendered.bind(cam_id))
		_markers[cam_id] = marker
		_append_effect(camera, marker)
	_streams[stream_id] = {kind = kind, viewport = viewport, camera = camera, effect = effect}
	if _flush_vp != null:
		# Re-adding makes it the newest viewport again, so it renders after this one.
		remove_child(_flush_vp)
		add_child(_flush_vp, false, Node.INTERNAL_MODE_BACK)


static func _append_effect(camera: Camera3D, effect: CompositorEffect) -> void:
	if camera.compositor == null:
		camera.compositor = Compositor.new()
	var effects: Array[CompositorEffect] = camera.compositor.compositor_effects
	effects.append(effect)
	camera.compositor.compositor_effects = effects


static func _remove_effect(camera: Camera3D, effect: CompositorEffect) -> void:
	if effect == null or camera.compositor == null:
		return
	var effects: Array[CompositorEffect] = camera.compositor.compositor_effects
	effects.erase(effect)
	camera.compositor.compositor_effects = effects


func _build_flush_viewport() -> void:
	_flush_vp = SubViewport.new()
	_flush_vp.name = "ReadbackHook"
	_flush_vp.size = Vector2i(2, 2)
	_flush_vp.own_world_3d = true
	_flush_vp.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	var cam := Camera3D.new()
	cam.current = true
	cam.compositor = Compositor.new()
	var effects: Array[CompositorEffect] = [RenderHookEffect.new(_on_flush_render)]
	cam.compositor.compositor_effects = effects
	_flush_vp.add_child(cam)
	add_child(_flush_vp, false, Node.INTERNAL_MODE_BACK)


func _process(delta: float) -> void:
	_accept_clients()
	if draw_while_hidden and not _hidden_draw_queued and not DisplayServer.window_can_draw() \
			and DisplayServer.get_name() != "headless" and get_client_count() > 0:
		# Deferred so it runs after every node's _process, like the engine's own draw.
		_hidden_draw_queued = true
		_hidden_step = delta
		_draw_hidden.call_deferred()
	if auto_capture:
		var now := Time.get_ticks_usec()
		if auto_capture_hz <= 0.0 or now >= _auto_next_usec:
			capture(_auto_seq, (now - _auto_t0_usec) / 1e6)
			_auto_seq += 1
			if auto_capture_hz > 0.0:
				var period := int(1e6 / auto_capture_hz)
				# Catch up by whole periods so the rate stays exact without bursting.
				_auto_next_usec = maxi(_auto_next_usec + period, now - period)


func _draw_hidden() -> void:
	_hidden_draw_queued = false
	if not DisplayServer.window_can_draw():
		RenderingServer.force_draw(false, _hidden_step)


func _accept_clients() -> void:
	while _tcp.is_connection_available():
		var peer := _tcp.take_connection()
		var sender := ClientSender.new(peer)
		_clients_mutex.lock()
		_clients.append(sender)
		_clients_mutex.unlock()
		print("[sensor_stream] client connected: ", sender.address)
		client_connected.emit(sender.address)
	var dead := []
	_clients_mutex.lock()
	for c in _clients:
		if not c.alive:
			dead.append(c)
	for c in dead:
		_clients.erase(c)
	_clients_mutex.unlock()
	for c in dead:
		c.stop()
		print("[sensor_stream] client disconnected: ", c.address)
		client_disconnected.emit(c.address)


func _on_frame_pre_draw() -> void:
	if not _pending_capture:
		return
	_pending_capture = false
	if not enabled or _streams.is_empty():
		return
	if idle_without_clients and get_client_count() == 0:
		return
	var t0 := Time.get_ticks_usec()
	_last_seq = _pending_seq
	_stat_captures += 1

	var job_id := _next_job
	_next_job += 1
	var requests := []
	var ids := _streams.keys()
	ids.sort()
	for sid: int in ids:
		var s: Dictionary = _streams[sid]
		var vp: Viewport = s.viewport
		if not is_instance_valid(vp) or not is_instance_valid(s.camera):
			continue
		var size: Vector2i = _viewport_size(vp)
		var fmt := FORMAT_RGB8 if s.kind == Kind.COLOR else FORMAT_DEPTH_F32
		var header := _make_header(sid, _pending_seq, _pending_time, size, fmt, _intrinsics(s.camera, size))
		requests.append({sid = sid, kind = s.kind, header = header, size = size,
			texture = vp.get_texture().get_rid(), viewport = vp, effect = s.effect,
			camera_id = s.camera.get_instance_id()})
	if requests.is_empty():
		return

	_jobs_mutex.lock()
	_jobs[job_id] = {seq = _pending_seq, frame = Engine.get_frames_drawn(),
		expected = requests.size(), parts = {}}
	for old_id in _jobs.keys():
		if old_id <= job_id - MAX_JOBS_IN_FLIGHT:
			_jobs.erase(old_id)
			_stat_abandoned += 1
	_jobs_mutex.unlock()

	if _has_rd:
		RenderingServer.call_on_render_thread(_arm.bind(job_id, requests))
	else:
		_pending_sync = [job_id, requests]
	_note_main_usec(Time.get_ticks_usec() - t0)


func _on_frame_post_draw() -> void:
	if _has_rd:
		RenderingServer.call_on_render_thread(_issue_if_still_armed)
	elif not _pending_sync.is_empty():
		_sync_readback(_pending_sync[0], _pending_sync[1])
		_pending_sync = []


## Render thread, before the frame is drawn.
func _arm(job_id: int, requests: Array) -> void:
	_rt_job_id = job_id
	_rt_requests = requests


## Render thread, from the marker effect on each streamed camera.
func _on_camera_rendered(_render_data: RenderData, camera_id: int) -> void:
	_rt_camera_job[camera_id] = _rt_job_id


## Render thread, from the hook viewport that renders after the streamed ones.
func _on_flush_render(_render_data: RenderData) -> void:
	if _rt_job_id < 0:
		return
	for r: Dictionary in _rt_requests:
		if _rt_camera_job.get(r.camera_id, -1) != _rt_job_id:
			return  # a streamed camera hasn't rendered yet: let the post-draw path handle it
	_issue_readbacks(_rt_job_id, _rt_requests)
	_rt_job_id = -1
	_rt_requests = []


## Render thread, after the frame was drawn.
func _issue_if_still_armed() -> void:
	if _rt_job_id < 0:
		return
	_stat_late += 1
	_issue_readbacks(_rt_job_id, _rt_requests)
	_rt_job_id = -1
	_rt_requests = []


## Render thread.
func _issue_readbacks(job_id: int, requests: Array) -> void:
	var rd := RenderingServer.get_rendering_device()
	for r: Dictionary in requests:
		var ok := false
		if _rt_camera_job.get(r.camera_id, -1) != job_id:
			# The camera didn't render this frame (viewport not updating, or hidden): its
			# image belongs to an older frame and must not be stamped with this seq.
			pass
		elif r.kind == Kind.COLOR:
			ok = _packer.pack_and_read(r.sid, r.texture, r.size,
				_on_readback.bind(job_id, r.sid, r.header))
		else:
			var effect = r.effect
			if effect.buffer.is_valid() and effect.size == r.size:
				ok = rd.buffer_get_data_async(effect.buffer,
					_on_readback.bind(job_id, r.sid, r.header), 0, r.size.x * r.size.y * 4) == OK
		if not ok:
			_jobs_mutex.lock()
			if _jobs.has(job_id):
				_jobs[job_id].expected -= 1
			_jobs_mutex.unlock()
	_try_complete(job_id)


func _sync_readback(job_id: int, requests: Array) -> void:
	for r: Dictionary in requests:
		if r.kind != Kind.COLOR:
			continue
		var img: Image = r.viewport.get_texture().get_image()
		if img == null or img.is_empty():
			continue  # headless: nothing is rendered
		if img.get_format() != Image.FORMAT_RGB8:
			img.convert(Image.FORMAT_RGB8)
		_on_readback(img.get_data(), job_id, r.sid, r.header)


## Render thread (or main thread on the synchronous path). The callback receives the
## data first; bound arguments follow.
func _on_readback(data: PackedByteArray, job_id: int, stream_id: int, header: PackedByteArray) -> void:
	_jobs_mutex.lock()
	if _jobs.has(job_id):
		_jobs[job_id].parts[stream_id] = [header, data]
	_jobs_mutex.unlock()
	_try_complete(job_id)


func _try_complete(job_id: int) -> void:
	_jobs_mutex.lock()
	var job: Dictionary = _jobs.get(job_id, {})
	if job.is_empty() or job.parts.size() < job.expected:
		_jobs_mutex.unlock()
		return
	_jobs.erase(job_id)
	_jobs_mutex.unlock()
	if job.expected <= 0:
		return
	var messages := []
	var ids: Array = job.parts.keys()
	ids.sort()
	for sid in ids:
		messages.append_array(job.parts[sid])
	_stat_sets += 1
	_stat_latency_frames_sum += Engine.get_frames_drawn() - job.frame
	_clients_mutex.lock()
	for c in _clients:
		if c.alive:
			c.offer(messages)
	_clients_mutex.unlock()


func _note_main_usec(usec: int) -> void:
	_stat_main_usec_sum += usec
	_stat_main_samples += 1


static func _viewport_size(vp: Viewport) -> Vector2i:
	if vp is SubViewport:
		return (vp as SubViewport).size
	return Vector2i(vp.get_visible_rect().size)


## Pinhole intrinsics of what `cam` renders into an image of `size`, in the OpenCV
## convention where the centre of the top-left pixel is (0, 0). Assumes a perspective
## camera without frustum offset, which _add_stream checks.
static func _intrinsics(cam: Camera3D, size: Vector2i) -> PackedFloat32Array:
	var w := float(size.x)
	var h := float(size.y)
	var t := tan(deg_to_rad(cam.fov) * 0.5)
	var f := (h * 0.5) / t if cam.keep_aspect == Camera3D.KEEP_HEIGHT else (w * 0.5) / t
	return PackedFloat32Array([f, f, (w - 1.0) * 0.5, (h - 1.0) * 0.5])


static func _make_header(stream_id: int, seq: int, sim_time: float, size: Vector2i,
		fmt: int, k: PackedFloat32Array) -> PackedByteArray:
	var b := StreamPeerBuffer.new()
	b.big_endian = false
	b.put_data(MAGIC.to_ascii_buffer())
	b.put_u16(VERSION)
	b.put_u16(stream_id)
	b.put_u32(seq)
	b.put_double(sim_time)
	b.put_u16(size.x)
	b.put_u16(size.y)
	b.put_u8(fmt)
	b.put_data(PackedByteArray([0, 0, 0]))
	b.put_u32(size.x * size.y * (3 if fmt == FORMAT_RGB8 else 4))
	for v in k:
		b.put_float(v)
	return b.data_array
