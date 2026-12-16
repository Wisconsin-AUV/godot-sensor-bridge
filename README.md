# godot-sensor-bridge

Get rendered sensor data out of Godot 4, quickly, without linking ROS (or anything else)
into the engine. A replacement for Unity's ROS-TCP-Connector, for Godot.

```
Godot ──────────────────────────────── TCP :9200, frame stream v0 ───┬──▶ Python (godot_bridge_client, numpy only)
  SensorStreamServer node                                            └──▶ ROS 2 node ──▶ sensor_msgs/Image + CameraInfo
  - async GPU readback, RGB packed on the GPU
  - linear depth from the camera's own depth buffer
  - one sender thread per client, newest frame wins
```

| Part | Where | |
|---|---|---|
| Godot addon | [`addons/sensor_stream/`](addons/sensor_stream/README.md) | `SensorStreamServer` node, GDScript only |
| Python client | [`python/`](python/README.md) | `godot_bridge_client`: connect, pair streams by `seq`, numpy arrays + intrinsics |
| ROS 2 node | [`ros/`](ros/README.md) | republishes as `sensor_msgs/Image` + `CameraInfo` stamped with sim time |
| Protocol | [`docs/PROTOCOL.md`](docs/PROTOCOL.md) | frame stream v0: 48-byte header + raw pixels |
| Example | `project.godot`, `example/` | stereo camera + depth, internal or external (UDP) pose source |
| Tools | `tools/` | end-to-end calibration check, benchmarks |

Nothing in the addon or the clients is specific to one robot. Stream ids, ports, topic
names and frame ids are all configurable; the defaults follow a stereo camera
(0 = left RGB, 1 = right RGB, 2 = depth registered to the left image).

## Quick start

```sh
godot --path .                          # the example: stereo rig orbiting a few objects
pip install -e python/
python -m godot_bridge_client           # prints sets/s and MB/s from 127.0.0.1:9200
```

```python
from godot_bridge_client import BridgeClient

with BridgeClient("127.0.0.1", 9200) as client:
    fs = client.get(timeout=1.0)     # newest complete set (left, right, depth) or None
    bgr, depth, k = fs.left_bgr(), fs.depth, fs.k
```

In Godot:

```gdscript
const SensorStreamServer := preload("res://addons/sensor_stream/sensor_stream_server.gd")

var server := SensorStreamServer.new()
add_child(server)
server.add_color_stream(0, left_viewport)
server.add_color_stream(1, right_viewport)
server.add_depth_stream(2, left_viewport)

func _process(_delta):
	# after placing the cameras at the pose this frame shows:
	server.capture(seq, sim_time)
```

The example takes user args after `--`, e.g. `godot --path . -- --res=640x360 --no-vsync --fps=60`.
See the header of [`example/example.gd`](example/example.gd). With `--pose-udp=PORT` it
takes poses and stamps from UDP datagrams instead of its internal clock, which is how a
simulator would drive it.

## How it works

See the [addon README](addons/sensor_stream/README.md) for the details. In short:

- **No stalls.** Nothing calls `Viewport.get_image()` (a synchronous GPU→CPU copy). RGB is
  packed from RGBA to RGB8 by a compute shader and downloaded with
  `RenderingDevice.buffer_get_data_async`, so the bytes arrive already in wire format and
  GDScript never touches a pixel. The readbacks are issued in the same frame the cameras
  rendered (from a `CompositorEffect` on a tiny viewport that renders after them), so the
  data is on the CPU one frame later.
- **Depth.** A `CompositorEffect` on the camera converts its reverse-Z depth buffer into
  metres along the optical axis in a compute pass. It is the same render as the colour
  image, so registration is exact and there is no second render.
- **Stamps.** `capture(seq, sim_time)` stamps the frame being rendered. A marker effect on
  each camera proves the camera rendered in that frame before its image gets the stamp;
  `tools/check_calibration.py` draws the seq into the scene and checks every image against
  its header.
- **Slow clients.** One thread per client, one set in flight and one waiting. Newer sets
  replace the waiting one, so a slow client skips frames and never delays the renderer or
  the other clients. Clients that accept nothing for 5 s are dropped.

## Performance

Measured on an Apple M1 Max (macOS, Metal, Godot 4.8), example scene, left + right RGB +
depth at 1280x720, 30 Hz, one Python client. Reproduce with `tools/bench.py`.

| | Result | Target |
|---|---|---|
| Stream rate, Python client | 30.0 sets/s, 0 dropped, 276 MB/s | 30 Hz |
| Stream rate, `ros2 topic hz` in Docker (compose) on left / right / depth | 30.0 / 30.0 / 30.0 Hz | 30 Hz |
| Frame time, streaming off → on (vsync off, uncapped) | 3.14 → 3.32 ms mean (+0.18), p99 7.39 → 7.37 ms | < +5 ms |
| same at 640x360 | +0.09 ms mean | |
| Main-thread cost per captured frame | 0.08 ms | |
| GPU readback latency | 1 frame | |
| Pose sent → set complete in Python, vsync off, 60 fps cap | 13.4 ms mean, p95 22.1 ms (640x360: 10.5 / 17.4) | < 50 ms |
| same, vsync on, 120 Hz display | 28.8 ms mean, p95 35.4 ms | < 50 ms |
| same, vsync on, 60 fps | 46.2 ms mean, p95 55.8 ms | < 50 ms |
| ROS node CPU in Docker, 720p, 3 topics | 14–20 % of one core | |
| Depth error (calibration wall at 3 m, box face at 1.3 m) | < 0.001 mm | |
| Marker reprojection error with streamed intrinsics | < 0.5 px | |

Vsync is the one thing that matters for latency: the swap chain queues frames, and every
queued frame is a frame of delay. Turn it off for sensor renderers and cap the frame rate
with `Engine.max_fps`.

On macOS the ROS node runs in Docker and reaches Godot at `host.docker.internal:9200`.
Docker Desktop forwards host→container TCP at a roughly fixed cost per packet, so the
network MTU decides the throughput: about 170 MB/s at MTU 1500 (720p arrives at ~17 Hz),
about 1 GB/s at 65535. `ros/docker/compose.yaml` sets 65535; plain `docker run` on the
default bridge already has it. See [`ros/README.md`](ros/README.md).

The GDScript path keeps up with these targets with room to spare, so there is no
GDExtension fast path yet. A shared-memory transport for Linux could go behind the same
API later; it doesn't help on macOS, where ROS runs in Docker's VM and only TCP crosses
over.

## Checks

```sh
python tools/check_calibration.py               # depth, intrinsics, disparity, stamps, over the real stream
python tools/check_calibration.py --res 643x359 --msaa 4
python tools/bench.py frametime                 # streaming off vs on
python tools/bench.py latency --no-vsync --fps 60
pytest python/tests
```

The tools find Godot on `PATH` or in `$GODOT`.

## Using the addon in your project

The addon has no dependencies and needs no plugin enabled; it only has to live at
`res://addons/sensor_stream/`. CI publishes an `addon` branch that holds just that folder
at its root, so the recommended way to vendor it is a submodule of that branch:

```sh
git submodule add -b addon <repo-url> godot/addons/sensor_stream
git submodule update --remote godot/addons/sensor_stream    # to update
```

`tools/publish_addon_branch.sh` builds the same branch locally. Copying the folder works
too.

## Limitations and plans

- Forward+ or Mobile renderer. On Compatibility, RGB uses a slow synchronous readback and
  depth is not available.
- Perspective cameras only; images are ideal pinhole images (no distortion, no noise).
- Planned: a client→server control channel (subscribe to streams, change resolution),
  more sensor types (imaging sonar, `MONO8`), ROS→Godot messages (debug markers).

## License

MIT
