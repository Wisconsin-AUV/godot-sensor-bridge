# sensor_stream

A Godot 4 addon that streams rendered camera images (RGB and linear depth) out of the
engine over TCP, fast enough for 1280x720 stereo + depth at 30 Hz without slowing the
renderer. Clients get raw pixels with a small header (frame stream v0); there is a
numpy-only Python client and a ROS 2 node in the godot-sensor-bridge repo this addon
comes from (see `docs/PROTOCOL.md` there).

Requires Godot 4.4+ (developed on 4.8) and the Forward+ or Mobile renderer. On the
Compatibility renderer RGB falls back to a synchronous readback and depth is unavailable.
GDScript only; no GDExtension, no ROS.

## Use

Copy this folder to `res://addons/sensor_stream/` (no plugin needs enabling), then:

```gdscript
const SensorStreamServer := preload("res://addons/sensor_stream/sensor_stream_server.gd")

var server := SensorStreamServer.new()
server.port = 9200
add_child(server)
server.add_color_stream(0, left_viewport)    # any Viewport with a Camera3D
server.add_color_stream(1, right_viewport)
server.add_depth_stream(2, left_viewport)    # linear depth registered to the left image

func _process(_delta):
	# ...move the cameras to the pose this frame shows, then:
	server.capture(seq, sim_time)
```

`capture(seq, sim_time)` stamps the frame being rendered now. Every stream of that frame
goes out with the same stamp, so clients pair them by `seq`. If your renderer runs faster
than your pose source, calling `capture` every frame is fine: a repeated `seq` is ignored
(`skip_repeated_seq`). Projects with no external clock can set `auto_capture = true`.

The `class_name SensorStreamServer` also works once the editor has scanned the project;
preloading works on a fresh clone too.

## What it does per captured frame

1. While the frame is drawn, right after the streamed cameras have rendered, a compute
   shader packs each RGB viewport to tightly packed RGB8, and every stream is queued for
   download with `RenderingDevice.buffer_get_data_async`. Nothing waits on the GPU.
2. Depth comes from a `CompositorEffect` added to the camera: a compute pass turns the
   camera's own depth buffer into metres along the optical axis (`+inf` where nothing was
   drawn). Same render, so it is exactly registered to the colour image, and it costs a
   fraction of a millisecond instead of a second render. The effect is appended after any
   effects the camera already has.
3. A frame later the bytes arrive on the CPU, already in wire format, and are handed to one
   sender thread per client. A client keeps one set in flight and one waiting; newer sets
   replace the waiting one, so slow clients skip frames instead of building a backlog,
   and a client that accepts nothing for 5 s is dropped.

The main thread spends about 0.08 ms per captured frame.

## Properties

| Property | Default | |
|---|---|---|
| `port` | 9200 | TCP port |
| `bind_address` | `"*"` | `"*"` = all interfaces (Docker containers need this to reach the host) |
| `enabled` | true | stop capturing without disconnecting clients |
| `idle_without_clients` | true | skip all GPU work while nobody is connected |
| `skip_repeated_seq` | true | ignore `capture` calls that repeat the last seq |
| `auto_capture` / `auto_capture_hz` | false / 30 | capture on a timer with internal stamps |
| `draw_while_hidden` | true | keep rendering while the window is minimized or (macOS) fully covered, as long as a client is connected |

Signals: `client_connected(address)`, `client_disconnected(address)`.
`get_stats()` returns counters (captures, sets, readback latency, per-client drops).

## Intrinsics

Each header carries `fx, fy, cx, cy` computed from the `Camera3D` (`fov`, `keep_aspect`)
and the viewport size, OpenCV convention (centre of the top-left pixel is `(0, 0)`).
Only perspective cameras without frustum offset are supported. Images are ideal pinhole
images with no distortion.

## Latency and vsync

The renderer's swap chain adds latency when vsync is on: measured pose-to-client latency
for 1280x720 stereo + depth on an M1 Max is about 13 ms with vsync off and a 60 fps cap,
29 ms with vsync on a 120 Hz display, and 46 ms (p95 56 ms) with vsync at 60 fps. A simulator's
sensor renderer has no reason to wait for the display, so turn vsync off and cap the
frame rate instead:

```gdscript
DisplayServer.window_set_vsync_mode(DisplayServer.VSYNC_DISABLED)
Engine.max_fps = 60
```
