extends Node3D
## Example for the sensor_stream addon: a stereo camera (left/right RGB + depth registered
## to the left eye) streamed with SensorStreamServer.
##
## The camera rig is driven the way a simulator would drive it: a pose source ticks at a
## fixed rate, every tick has a seq and a sim_time, and each rendered frame is captured
## with the stamp of the pose it shows. By default the pose source is internal (a slow
## orbit at 30 Hz). With --pose-udp=PORT it is external: datagrams in the WAUV pose v0
## layout (`<4sI8d`: "WAUV", seq, sim_time, x, y, z, qw, qx, qy, qz, world Z-up/X-forward).
##
## User args (after `--`):
##   --res=1280x720        eye resolution (default 1280x720)
##   --port=9200           frame stream port
##   --pose-udp=9100       take poses and stamps from UDP instead of the internal orbit
##   --rate=30             internal pose rate in Hz
##   --scene=calib         flat wall with markers at known positions, camera fixed (for tests)
##   --msaa=2              3D MSAA on the eye viewports (0, 2, 4, 8)
##   --no-vsync            render as fast as possible
##   --fps=60              cap the frame rate (e.g. to emulate a 60 Hz display)
##   --bench=SEC           measure frame time with streaming off then on, SEC each, then quit
##   --quit-after-sec=N    quit after N seconds

const SensorStreamServerScript := preload("res://addons/sensor_stream/sensor_stream_server.gd")

const FOV_DEG := 80.0
const BASELINE := 0.05
## Calibration scene: a wall facing the camera at this distance, with black square
## markers at these (x, y) positions on it (metres, camera looks down -Z, +Y up).
const CALIB_DISTANCE := 3.0
const CALIB_MARKERS := [Vector2(1.2, 0.8), Vector2(-1.4, -0.6)]
const CALIB_MARKER_SIZE := 0.3
## Calibration scene: the low 16 bits of the seq each frame is captured with are drawn as
## a row of black/white squares, so a client can check that the image it got was really
## rendered from the seq in its header.
const SEQ_BITS := 16
const SEQ_ROW_Y := -1.2
const SEQ_SPACING := 0.2

var _seq_materials: Array[StandardMaterial3D] = []

var server: SensorStreamServerScript
var rig: Node3D
var left_vp: SubViewport
var right_vp: SubViewport

var _res := Vector2i(1280, 720)
var _port := 9200
var _pose_port := 0
var _rate := 30.0
var _scene := "demo"
var _bench_sec := 0.0
var _quit_after := -1.0
var _msaa := Viewport.MSAA_DISABLED

var _udp: PacketPeerUDP
var _seq := 0
var _sim_time := 0.0
var _tick_accum := 0.0
var _elapsed := 0.0
var _hud: Label
var _bench := {}


func _ready() -> void:
	_parse_args()
	_build_world()
	_build_rig()

	server = SensorStreamServerScript.new()
	server.name = "SensorStreamServer"
	server.port = _port
	add_child(server)
	server.add_color_stream(0, left_vp)
	server.add_color_stream(1, right_vp)
	server.add_depth_stream(2, left_vp)

	if _pose_port > 0:
		_udp = PacketPeerUDP.new()
		var err := _udp.bind(_pose_port, "127.0.0.1")
		print("[example] pose source: udp://127.0.0.1:%d (err=%d)" % [_pose_port, err])
	_build_hud()
	if _bench_sec > 0.0:
		_bench = {phase = "warmup", t0 = 0.0, frames = PackedFloat64Array()}


func _parse_args() -> void:
	for arg in OS.get_cmdline_user_args():
		var val := arg.get_slice("=", 1)
		if arg.begins_with("--res="):
			var wh := val.split("x")
			_res = Vector2i(int(wh[0]), int(wh[1]))
		elif arg.begins_with("--port="):
			_port = int(val)
		elif arg.begins_with("--pose-udp="):
			_pose_port = int(val)
		elif arg.begins_with("--rate="):
			_rate = float(val)
		elif arg.begins_with("--scene="):
			_scene = val
		elif arg.begins_with("--msaa="):
			_msaa = {"0": Viewport.MSAA_DISABLED, "2": Viewport.MSAA_2X, "4": Viewport.MSAA_4X,
				"8": Viewport.MSAA_8X}.get(val, Viewport.MSAA_DISABLED)
		elif arg == "--no-vsync":
			DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
			Engine.max_fps = 0
		elif arg.begins_with("--fps="):
			Engine.max_fps = int(val)
		elif arg.begins_with("--bench="):
			_bench_sec = float(val)
		elif arg.begins_with("--quit-after-sec="):
			_quit_after = float(val)


func _process(delta: float) -> void:
	_elapsed += delta
	var t0 := Time.get_ticks_usec()
	if _udp != null:
		_poll_pose_udp()
	else:
		# Internal pose source: advance in whole ticks, like a fixed-step simulator.
		_tick_accum += delta
		var period := 1.0 / _rate
		if _tick_accum >= period:
			var ticks := floori(_tick_accum / period)
			_tick_accum -= ticks * period
			_seq += ticks
			_sim_time = _seq * period
			if _scene != "calib":
				_place_rig_on_orbit(_sim_time)
	_sync_eyes()
	for i in _seq_materials.size():
		_seq_materials[i].albedo_color = Color.WHITE if (_seq >> i) & 1 else Color.BLACK
	server.capture(_seq, _sim_time)
	if _bench_sec > 0.0:
		_bench_step(delta)
	if _quit_after > 0.0 and _elapsed >= _quit_after:
		get_tree().quit()
	_update_hud(Time.get_ticks_usec() - t0)


func _poll_pose_udp() -> void:
	var best := PackedByteArray()
	var best_seq := -1
	while _udp.get_available_packet_count() > 0:
		var pkt := _udp.get_packet()
		if pkt.size() != 72 or pkt.slice(0, 4).get_string_from_ascii() != "WAUV":
			continue
		var s := pkt.decode_u32(4)
		if best_seq < 0 or ((s - best_seq) & 0xFFFFFFFF) < 0x80000000:
			best_seq = s
			best = pkt
	if best_seq < 0:
		return
	_seq = best_seq
	_sim_time = best.decode_double(8)
	var p := Vector3(best.decode_double(16), best.decode_double(24), best.decode_double(32))
	var q := Quaternion(-best.decode_double(56), best.decode_double(64), -best.decode_double(48),
		best.decode_double(40))
	# World Z-up/X-forward to Godot Y-up/-Z-forward.
	rig.position = Vector3(-p.y, p.z, -p.x)
	if q.length_squared() > 1e-9:
		rig.quaternion = q.normalized()


func _place_rig_on_orbit(t: float) -> void:
	var a := t * 0.25
	rig.position = Vector3(sin(a) * 4.0, 1.2 + 0.2 * sin(t * 0.7), cos(a) * 4.0)
	rig.look_at(Vector3(0, 0.8, 0), Vector3.UP)


func _build_world() -> void:
	var env := Environment.new()
	env.background_mode = Environment.BG_COLOR
	env.background_color = Color(0.55, 0.7, 0.85)
	env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
	env.ambient_light_color = Color.WHITE
	env.ambient_light_energy = 0.4
	env.tonemap_mode = Environment.TONE_MAPPER_FILMIC
	var we := WorldEnvironment.new()
	we.environment = env
	add_child(we)

	if _scene == "calib":
		_build_calib_wall()
		return

	var sun := DirectionalLight3D.new()
	sun.rotation_degrees = Vector3(-50, -35, 0)
	sun.shadow_enabled = true
	add_child(sun)

	var floor_mat := StandardMaterial3D.new()
	floor_mat.albedo_texture = _checker_texture()
	floor_mat.uv1_scale = Vector3(20, 20, 1)
	var floor_mesh := PlaneMesh.new()
	floor_mesh.size = Vector2(40, 40)
	_add_mesh(floor_mesh, floor_mat, Vector3.ZERO)

	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	for i in 24:
		var mesh: Mesh
		match i % 3:
			0:
				mesh = BoxMesh.new()
				mesh.size = Vector3.ONE * rng.randf_range(0.3, 1.0)
			1:
				mesh = SphereMesh.new()
				mesh.radius = rng.randf_range(0.2, 0.5)
				mesh.height = mesh.radius * 2.0
			2:
				mesh = CylinderMesh.new()
				mesh.height = rng.randf_range(0.5, 2.0)
		var mat := StandardMaterial3D.new()
		mat.albedo_color = Color.from_hsv(rng.randf(), 0.7, 0.9)
		var r := rng.randf_range(1.0, 7.0)
		var a := rng.randf() * TAU
		_add_mesh(mesh, mat, Vector3(cos(a) * r, 0.5, sin(a) * r))


func _build_calib_wall() -> void:
	var white := StandardMaterial3D.new()
	white.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	white.albedo_color = Color.WHITE
	var wall := QuadMesh.new()
	wall.size = Vector2(20, 20)
	_add_mesh(wall, white, Vector3(0, 0, -CALIB_DISTANCE))
	var black := StandardMaterial3D.new()
	black.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	black.albedo_color = Color.BLACK
	for m: Vector2 in CALIB_MARKERS:
		var quad := QuadMesh.new()
		quad.size = Vector2.ONE * CALIB_MARKER_SIZE
		_add_mesh(quad, black, Vector3(m.x, m.y, -CALIB_DISTANCE + 0.001))
	for i in SEQ_BITS:
		var mat := StandardMaterial3D.new()
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		_seq_materials.append(mat)
		var quad := QuadMesh.new()
		quad.size = Vector2.ONE * SEQ_SPACING * 0.75
		_add_mesh(quad, mat, Vector3((i - (SEQ_BITS - 1) * 0.5) * SEQ_SPACING, SEQ_ROW_Y,
			-CALIB_DISTANCE + 0.001))
	# A red square nearer the camera, top left, to check image orientation and depth edges.
	var red := StandardMaterial3D.new()
	red.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	red.albedo_color = Color.RED
	var box := BoxMesh.new()
	box.size = Vector3(0.4, 0.4, 0.4)
	_add_mesh(box, red, Vector3(-0.6, 0.35, -1.5))


func _add_mesh(mesh: Mesh, mat: Material, pos: Vector3) -> void:
	var mi := MeshInstance3D.new()
	mi.mesh = mesh
	mi.material_override = mat
	mi.position = pos
	add_child(mi)


func _checker_texture() -> ImageTexture:
	var img := Image.create(64, 64, false, Image.FORMAT_RGB8)
	for y in 64:
		for x in 64:
			var on := ((x / 32) + (y / 32)) % 2 == 0
			img.set_pixel(x, y, Color(0.85, 0.85, 0.85) if on else Color(0.3, 0.3, 0.35))
	return ImageTexture.create_from_image(img)


## The rig is the left eye's pose; the right eye sits BASELINE to its right. Each eye
## renders into its own SubViewport so the main window isn't one of the streamed images.
func _build_rig() -> void:
	rig = Node3D.new()
	rig.name = "StereoRig"
	add_child(rig)
	left_vp = _make_eye("LeftEye")
	right_vp = _make_eye("RightEye")


func _make_eye(eye_name: String) -> SubViewport:
	var vp := SubViewport.new()
	vp.name = eye_name
	vp.size = _res
	vp.render_target_update_mode = SubViewport.UPDATE_ALWAYS
	vp.msaa_3d = _msaa
	var cam := Camera3D.new()
	cam.fov = FOV_DEG
	cam.keep_aspect = Camera3D.KEEP_HEIGHT
	cam.near = 0.05
	cam.far = 100.0
	cam.current = true
	vp.add_child(cam)
	add_child(vp)
	return vp


## A Camera3D inside a SubViewport doesn't inherit transforms from the scene, so the eye
## cameras are placed from the rig every frame.
func _sync_eyes() -> void:
	var t := rig.global_transform
	left_vp.get_camera_3d().global_transform = t
	right_vp.get_camera_3d().global_transform = t.translated_local(Vector3(BASELINE, 0, 0))


func _build_hud() -> void:
	var layer := CanvasLayer.new()
	add_child(layer)
	var view := TextureRect.new()
	view.set_anchors_preset(Control.PRESET_FULL_RECT)
	view.expand_mode = TextureRect.EXPAND_IGNORE_SIZE
	view.stretch_mode = TextureRect.STRETCH_KEEP_ASPECT_CENTERED
	view.texture = left_vp.get_texture()
	layer.add_child(view)
	_hud = Label.new()
	_hud.position = Vector2(10, 8)
	_hud.add_theme_color_override("font_outline_color", Color.BLACK)
	_hud.add_theme_constant_override("outline_size", 5)
	layer.add_child(_hud)


func _update_hud(_usec: int) -> void:
	if Engine.get_process_frames() % 15 != 0:
		return
	var st := server.get_stats()
	_hud.text = "%d fps   seq %d   sim_time %.2f   clients %d   sets %d   readback %.1f frames" % [
		Engine.get_frames_per_second(), _seq, _sim_time, st.clients.size(), st.sets_completed,
		st.mean_readback_latency_frames]


## Frame-time benchmark: warm up, then the same scene with streaming disabled and enabled.
## Prints one JSON line per phase, prefixed with [bench].
func _bench_step(delta: float) -> void:
	var b := _bench
	b.t0 += delta
	if b.phase != "warmup":
		b.frames.append(delta)
	var limit := 3.0 if b.phase == "warmup" else _bench_sec
	if b.t0 < limit:
		return
	if b.phase != "warmup":
		var f: PackedFloat64Array = b.frames
		f.sort()
		var total := 0.0
		for v in f:
			total += v
		var st := server.get_stats()
		print("[bench] ", JSON.stringify({
			phase = b.phase, res = "%dx%d" % [_res.x, _res.y], frames = f.size(),
			mean_ms = 1000.0 * total / f.size(), p50_ms = 1000.0 * f[f.size() / 2],
			p95_ms = 1000.0 * f[int(f.size() * 0.95)], p99_ms = 1000.0 * f[int(f.size() * 0.99)],
			stats = st}))
	match b.phase:
		"warmup":
			b.phase = "off"
			server.enabled = false
		"off":
			b.phase = "on"
			server.enabled = true
		"on":
			get_tree().quit()
			return
	b.t0 = 0.0
	b.frames = PackedFloat64Array()
