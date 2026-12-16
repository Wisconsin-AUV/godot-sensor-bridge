# godot_bridge_ros

ROS 2 node that republishes the frame stream as `sensor_msgs/Image` + `CameraInfo`, stamped with sim time. Default topics match zed_wrapper (`/zed/zed_node/...`). Tested on Humble.

```sh
docker compose -f ros/docker/compose.yaml up --build
```

Runs with host network and host IPC. Other ROS containers need the same (`--network host --ipc host`) to get the images at full rate.

Native: `pip3 install --user --no-deps ./python`, then build `ros/godot_bridge_ros` in a colcon workspace and `ros2 launch godot_bridge_ros bridge.launch.py host:=...`. Parameters are in `config/bridge.yaml`.
