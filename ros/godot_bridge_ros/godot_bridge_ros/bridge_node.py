"""ROS 2 node: Godot frame stream -> sensor_msgs/Image + CameraInfo.

Connects to the frame stream with godot_bridge_client.BridgeClient and republishes
every complete frame set, stamped with the frame's simulation time.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from dataclasses import dataclass

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image

try:
    from godot_bridge_client import BridgeClient, Frame, FrameSet
except ImportError:  # pragma: no cover - environment problem, not a code path
    sys.exit(
        "godot_bridge_ros: cannot import godot_bridge_client. Install it from the repo's "
        "python/ dir into the Python that runs ROS (see ros/README.md for the Ubuntu 22.04 "
        "pip workaround)"
    )

from .conversions import DIRECT_BUFFER, ImageConverter, camera_info, stamp_from_sim_time

# Defaults follow zed_wrapper's topic layout so ZED consumers work unchanged.
DEFAULT_STREAMS = {
    "left": dict(
        id=0,
        image_topic="/zed/zed_node/left/image_rect_color",
        info_topic="/zed/zed_node/left/camera_info",
        frame_id="zed_left_camera_optical_frame",
        baseline_offset=False,
    ),
    "right": dict(
        id=1,
        image_topic="/zed/zed_node/right/image_rect_color",
        info_topic="/zed/zed_node/right/camera_info",
        frame_id="zed_right_camera_optical_frame",
        baseline_offset=True,
    ),
    "depth": dict(
        id=2,
        image_topic="/zed/zed_node/depth/depth_registered",
        info_topic="/zed/zed_node/depth/camera_info",
        frame_id="zed_left_camera_optical_frame",
        baseline_offset=False,
    ),
}


@dataclass
class _Stream:
    name: str
    id: int
    frame_id: str
    tx_baseline: float
    image_pub: object
    info_pub: object
    converter: ImageConverter
    info: CameraInfo | None = None
    info_key: tuple | None = None


class BridgeNode(Node):
    def __init__(self, **node_kwargs) -> None:
        super().__init__("godot_bridge", **node_kwargs)
        self.host = self.declare_parameter("host", "127.0.0.1").value
        self.port = int(self.declare_parameter("port", 9200).value)
        rgb_encoding = self.declare_parameter("rgb_encoding", "rgb8").value
        baseline = float(self.declare_parameter("baseline", 0.05).value)
        reliable = bool(self.declare_parameter("reliable", False).value)
        qos_depth = int(self.declare_parameter("qos_depth", 2).value)
        publish_clock = bool(self.declare_parameter("publish_clock", False).value)
        self.stats_interval = float(self.declare_parameter("stats_interval", 0.0).value)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=qos_depth,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.streams: list[_Stream] = []
        for name, d in DEFAULT_STREAMS.items():
            p = f"streams.{name}."
            if not self.declare_parameter(p + "enabled", True).value:
                continue
            frame_id = self.declare_parameter(p + "frame_id", d["frame_id"]).value
            offset = self.declare_parameter(p + "baseline_offset", d["baseline_offset"]).value
            self.streams.append(
                _Stream(
                    name=name,
                    id=int(self.declare_parameter(p + "id", d["id"]).value),
                    frame_id=frame_id,
                    tx_baseline=baseline if offset else 0.0,
                    image_pub=self.create_publisher(
                        Image, self.declare_parameter(p + "image_topic", d["image_topic"]).value, qos
                    ),
                    info_pub=self.create_publisher(
                        CameraInfo, self.declare_parameter(p + "info_topic", d["info_topic"]).value, qos
                    ),
                    converter=ImageConverter(rgb_encoding, frame_id),
                )
            )
        if not self.streams:
            raise ValueError("all streams are disabled")

        # /clock is what use_sim_time consumers need to make sense of the sim-time stamps.
        self.clock_pub = self.create_publisher(Clock, "/clock", 10) if publish_clock else None

        self.client = BridgeClient(self.host, self.port, streams=[s.id for s in self.streams])
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="godot-bridge-publish", daemon=True)

        self.get_logger().info(
            f"streams {', '.join(f'{s.name}={s.id}' for s in self.streams)}, rgb_encoding={rgb_encoding}, "
            f"qos={'reliable' if reliable else 'best_effort'} depth {qos_depth}, "
            f"{'zero-copy' if DIRECT_BUFFER else 'array.array'} image data"
        )

    def start(self) -> None:
        self.client.start()
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self.client.close()  # wakes the get() the publish thread may be blocked in
        self._thread.join(timeout=2.0)

    # Publishing runs on its own thread so a slow DDS write never stalls the executor,
    # and BridgeClient.get() always hands it the newest set, so a slow publish only
    # skips sets instead of falling behind.
    def _run(self) -> None:
        log = self.get_logger()
        target = f"{self.host}:{self.port}"
        connected = None  # unknown, so the first state is always logged
        streaming = False
        last_error = None
        stats_t0, stats_sets, stats_dropped0 = time.monotonic(), 0, 0
        while not self._stop.is_set():
            fs = self.client.get(timeout=0.5)
            if self._stop.is_set():
                break
            now_connected = self.client.connected
            if now_connected != connected:
                if now_connected:
                    log.info(f"connected to frame stream at {target}")
                elif connected:
                    log.warning(f"lost frame stream at {target} ({self.client.last_error}); reconnecting")
                else:
                    log.info(f"waiting for frame stream at {target}")
                connected, streaming = now_connected, False
            elif not now_connected and self.client.last_error != last_error:
                # The reason changes rarely (refused -> timeout); repeating it on every
                # retry would flood the log at the reconnect rate.
                log.debug(f"still waiting for {target}: {self.client.last_error}")
            last_error = self.client.last_error

            if fs is not None:
                if not streaming:
                    desc = ", ".join(
                        f"{s.name} {fs[s.id].header.width}x{fs[s.id].header.height} {fs[s.id].header.format.name}"
                        for s in self.streams
                    )
                    log.info(f"receiving frame sets: {desc}")
                    streaming = True
                self._publish(fs)
                stats_sets += 1

            if self.stats_interval > 0 and time.monotonic() - stats_t0 >= self.stats_interval:
                dt = time.monotonic() - stats_t0
                dropped = self.client.sets_dropped
                log.info(
                    f"published {stats_sets / dt:.1f} sets/s, skipped {(dropped - stats_dropped0) / dt:.1f}/s "
                    f"(newer set arrived before the previous one was published)"
                )
                stats_t0, stats_sets, stats_dropped0 = time.monotonic(), 0, dropped

    def _publish(self, fs: FrameSet) -> None:
        for s in self.streams:
            frame = fs[s.id]
            # Converting and serialising a multi-megabyte image is the node's main cost,
            # so skip it for topics nobody listens to. CameraInfo is cheap; it goes
            # out regardless so tools that wait for it (and rosbag) see it.
            if s.image_pub.get_subscription_count() > 0:
                s.image_pub.publish(s.converter.convert(frame))
            s.info_pub.publish(self._camera_info(s, frame))
        if self.clock_pub is not None:
            self.clock_pub.publish(Clock(clock=stamp_from_sim_time(fs.sim_time)))

    @staticmethod
    def _camera_info(s: _Stream, frame: Frame) -> CameraInfo:
        h = frame.header
        key = (h.width, h.height, h.intrinsics)
        if key != s.info_key:
            s.info, s.info_key = camera_info(frame, s.frame_id, s.tx_baseline), key
        else:
            s.info.header.stamp = stamp_from_sim_time(h.sim_time)
        return s.info


def _default_fastdds_profile() -> None:
    """Point Fast DDS at the package's large-data profile unless the user picked one.

    With Fast DDS's default 512 KB shared-memory segment, best-effort images bigger than
    the segment mostly arrive incomplete and are dropped (measured: 16-27 Hz of 30 even
    at 640x360). The profile is read when the participant is created, so this has to
    happen before rclpy.init. Other RMWs ignore the variable.
    """
    if "FASTRTPS_DEFAULT_PROFILES_FILE" in os.environ or "FASTDDS_DEFAULT_PROFILES_FILE" in os.environ:
        return
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory("godot_bridge_ros")
    except Exception:  # run from a source tree without an install; Fast DDS defaults then
        return
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = os.path.join(share, "config", "fastdds_large_data.xml")


def main(args=None) -> None:
    _default_fastdds_profile()
    rclpy.init(args=args)
    node = None
    try:
        node = BridgeNode()
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
