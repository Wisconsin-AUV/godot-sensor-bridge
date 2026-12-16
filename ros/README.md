# ROS 2 bridge

`godot_bridge_ros` is an ament_python package. Its `bridge_node` reads the frame stream
(`../docs/PROTOCOL.md`) with `godot_bridge_client` from `../python` and republishes each
stream as `sensor_msgs/Image` plus `sensor_msgs/CameraInfo`. Godot itself never links ROS.

- The stamps come from the frame's `sim_time`, not the wall clock. Set `publish_clock: true`
  for consumers running with `use_sim_time`.
- The node always publishes the newest complete set. If it falls behind, it skips sets
  rather than queueing them.
- The default topics and frame ids follow zed_wrapper, so ZED consumers work unchanged.
  Every topic and frame id is a parameter, so nothing ties the node to one robot.
- Image data goes into the message without a per-pixel Python loop. `rgb8` and `32FC1` pass
  the received buffer straight to the RMW. `bgr8` and `bgra8` take one vectorised numpy pass
  into a reused buffer.
- Tested on Humble. Jazzy should also work but hasn't been tested here.

## Run in Docker

The build context is the repo root, so the image installs the client from `python/` rather
than from a copy.

```sh
# on the host: Godot with the addon, or the fake server
python -m godot_bridge_client.fake_server --host 0.0.0.0 --port 9200 --res 1280x720

docker compose -f ros/docker/compose.yaml up --build          # node -> host.docker.internal:9200
docker compose -f ros/docker/compose.yaml exec bridge /ros_entrypoint.sh ros2 topic hz /zed/zed_node/left/image_rect_color
```

You can set `BRIDGE_HOST`, `BRIDGE_PORT`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` and
`ROS_DISTRO` in the environment. Without compose:

```sh
docker build -f ros/docker/Dockerfile -t godot-bridge-ros:humble .
docker run --rm --shm-size 512m godot-bridge-ros:humble \
    ros2 launch godot_bridge_ros bridge.launch.py host:=host.docker.internal port:=9200
```

Two settings matter for throughput:

- **Network MTU (Docker Desktop).** Docker Desktop relays TCP between the host and the
  container in user space, and the cost is roughly fixed per packet. Its default `bridge`
  network has MTU 65535, which gives about 1.05 GB/s from host to container. Any network
  you create, including the one compose makes for a project, defaults to MTU 1500, which
  gives about 170 MB/s. 720p needs 276 MB/s, so on an MTU 1500 network 720p arrived at
  16.6 Hz instead of 30. `compose.yaml` sets the project network's MTU to 65535 (override
  with `BRIDGE_NET_MTU`). If you attach the container to your own network, create it with
  `-o com.docker.network.driver.mtu=65535`.
- **`/dev/shm` size.** Fast DDS sends to subscribers on the same machine (or in the same
  container) through shared memory, and the node maps a 32 MB segment there. Docker's
  default `/dev/shm` is only 64 MB, so give the container `--shm-size 512m`. Compose does
  this already.

DDS discovery doesn't cross Docker Desktop's VM boundary, so a subscriber on the macOS
host won't see the topics. Run consumers in the same container (`exec`) or alongside it.

## Build natively

```sh
# 1. The client, into the Python that ROS uses. Ubuntu 22.04's pip needs the env var:
#    without it, pip installs an empty "UNKNOWN-0.0.0" package and still reports success.
DEB_PYTHON_INSTALL_LAYOUT=deb_system pip3 install --user --no-deps ./python
#    (24.04 / Jazzy: pip3 install --user --break-system-packages --no-deps ./python)

# 2. The package, in a colcon workspace
mkdir -p ~/ros2_ws/src && ln -s "$PWD/ros/godot_bridge_ros" ~/ros2_ws/src/
cd ~/ros2_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
source install/setup.bash

ros2 launch godot_bridge_ros bridge.launch.py                  # config/bridge.yaml
ros2 launch godot_bridge_ros bridge.launch.py params_file:=mine.yaml host:=10.0.0.5
ros2 run godot_bridge_ros bridge_node --ros-args -p rgb_encoding:=bgra8
colcon test --packages-select godot_bridge_ros && colcon test-result --all
```

numpy comes from apt (`python3-numpy`, through rosdep), and `--no-deps` stops pip from
installing a second copy.

### Fast DDS shared memory

The default Fast DDS shared-memory segment is 512 KB, smaller than a single 640x360 image.
A best-effort writer then reuses fragments before readers have taken them, and frames get
dropped. Measured without the fix: 16 to 27 Hz out of 30 at 640x360 and at 1280x720.
`bridge_node` therefore points `FASTRTPS_DEFAULT_PROFILES_FILE` at
`config/fastdds_large_data.xml` (a 32 MB segment) before it creates its participant. It
skips this if `FASTRTPS_DEFAULT_PROFILES_FILE` or `FASTDDS_DEFAULT_PROFILES_FILE` is already
set. The launch argument `fastdds_profile:=/path.xml` substitutes another profile. Other
RMWs ignore the variable. Only the publisher needs the larger segment.

## Parameters

| parameter | default | |
|---|---|---|
| `host` | `127.0.0.1` | frame stream server |
| `port` | `9200` | |
| `rgb_encoding` | `rgb8` | `rgb8` (no conversion), `bgr8`, `bgra8` (what zed_wrapper publishes). Depth is always `32FC1`, metres. |
| `baseline` | `0.05` | stereo baseline, metres; the right camera's `P[0,3] = Tx = -fx * baseline` |
| `reliable` | `false` | `false` = best effort (sensor-data QoS), `true` for subscribers that require reliable |
| `qos_depth` | `2` | KEEP_LAST depth |
| `publish_clock` | `false` | publish `/clock` from `sim_time` |
| `stats_interval` | `0.0` | seconds between "published N sets/s, skipped M/s" logs; 0 = off |
| `streams.<s>.enabled` | `true` | `<s>` is `left`, `right` or `depth` |
| `streams.<s>.id` | `0` / `1` / `2` | frame stream id: 0 left RGB, 1 right RGB, 2 depth registered to left |
| `streams.<s>.image_topic` | `/zed/zed_node/left/image_rect_color`, `/zed/zed_node/right/image_rect_color`, `/zed/zed_node/depth/depth_registered` | |
| `streams.<s>.info_topic` | `/zed/zed_node/{left,right,depth}/camera_info` | |
| `streams.<s>.frame_id` | `zed_left_camera_optical_frame` (left, depth), `zed_right_camera_optical_frame` (right) | |
| `streams.<s>.baseline_offset` | `false` / `true` / `false` | which camera's P gets the `Tx` term |

Launch arguments: `params_file`, `host`, `port` (the last two override the file), and
`fastdds_profile`.

CameraInfo uses `plumb_bob` with zero distortion, K from the frame header, identity R, and
P = [K | Tx], since the streams are ideal rectified pinhole images. The node fills it once
and only refreshes the stamp afterwards, unless the resolution or intrinsics change. It
also skips converting an image when nobody subscribes to that topic, but it publishes
CameraInfo regardless.

Connection state shows up in the log once per change: "waiting for", "connected to",
"receiving frame sets: …", and "lost …; reconnecting". Retries in between log at debug
level.

## Measured

Setup: Apple M1 Max, Docker Desktop (engine 29.5), `ros:humble-ros-base` arm64, Fast DDS.
The fake server runs natively on the host, and the node runs in the container against
`host.docker.internal`. The rates are averages over 10 to 15 s. They come from a subscriber
that counts serialized messages without deserializing them, running in the node's
container, while all three image topics are subscribed. They agree with
`ros2 topic hz --window 90` within 0.1 Hz, whether it watches one topic or runs once per
topic in parallel, so `ros2 topic hz` was not the bottleneck at these sizes. Node CPU is the
share of one core used by the `bridge_node` process, read from `/proc`.

| | left | right | depth | node CPU |
|---|---|---|---|---|
| 1280x720 @ 30, rgb8 | 30.0 Hz | 30.0 Hz | 30.0 Hz | 20% (12% with no subscribers) |
| 1280x720 @ 30, bgra8 | 30.0 Hz | 30.0 Hz | 30.0 Hz | 28% |
| 1280x720 @ 60, rgb8 | 59.9 Hz | 59.9 Hz | 59.9 Hz | 41%, 0 sets skipped |
| 640x360 @ 30, rgb8 | 30.0 Hz | 30.0 Hz | 30.0 Hz | 7% |
| 1280x720 @ 30, compose network at MTU 1500 | 16.7 Hz | 16.6 Hz | 16.6 Hz | |
| 1280x720 @ 30, no Fast DDS profile | 16.0 Hz | 26.7 Hz | 22.0 Hz | |
| 640x360 @ 30, no Fast DDS profile | 17.7 Hz | 27.2 Hz | 26.2 Hz | |

Raw TCP from host to container through `host.docker.internal`, one stream of zeros:
1.05 to 1.14 GB/s on the default bridge (MTU 65535), on a user network with MTU 65535,
and with `--network host`. On the fixed compose network it measured 845 MB/s while the
node was streaming 720p at the same time. It drops to 166 to 176 MB/s on any MTU 1500 network,
whether the name resolves over IPv4 or IPv6 and with or without `host-gateway`. 720p at
30 Hz needs 276 MB/s, so the defaults leave about 4x headroom.
