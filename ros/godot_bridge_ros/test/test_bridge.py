"""Needs a sourced ROS 2 environment and godot_bridge_client installed.

    colcon test --packages-select godot_bridge_ros  # or: pytest ros/godot_bridge_ros/test
"""

import os
import time

import numpy as np
import pytest
import rclpy
from godot_bridge_client import FrameReader, StreamId
from godot_bridge_client.fake_server import FakeServer
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, Image

from godot_bridge_ros import conversions
from godot_bridge_ros.conversions import ImageConverter, camera_info, stamp_from_sim_time


def _frames(width=64, height=36, seq=7, sim_time=12.345678901):
    """One set from the fake server, read back through the real wire format."""
    import socket

    srv = FakeServer(width=width, height=height, port=0)
    a, b = socket.socketpair()
    try:
        for m in srv.make_set(seq, sim_time):
            a.sendall(m)
        reader = FrameReader(b)
        return {f.stream_id: f for f in (reader.read() for _ in range(3))}
    finally:
        a.close()
        b.close()
        srv.close()


def _roundtrip(msg):
    return deserialize_message(serialize_message(msg), type(msg))


def test_stamp_is_sim_time():
    t = stamp_from_sim_time(12.345678901)
    assert (t.sec, t.nanosec) == (12, 345678901)
    t = stamp_from_sim_time(2.9999999999)  # rounds up across the second
    assert (t.sec, t.nanosec) == (3, 0)


def test_direct_buffer_path_is_used():
    # Humble and Jazzy both read uint8[] through the buffer protocol; if this ever
    # fails the node still works, just with an extra copy per image.
    assert conversions.DIRECT_BUFFER


@pytest.mark.parametrize("direct", [True, False])
@pytest.mark.parametrize(
    "encoding,channels,order", [("rgb8", 3, [0, 1, 2]), ("bgr8", 3, [2, 1, 0]), ("bgra8", 4, [2, 1, 0])]
)
def test_rgb_image(monkeypatch, direct, encoding, channels, order):
    monkeypatch.setattr(conversions, "DIRECT_BUFFER", direct)
    frames = _frames()
    left = frames[StreamId.LEFT_RGB]
    msg = _roundtrip(ImageConverter(encoding, "cam").convert(left))
    assert (msg.width, msg.height, msg.encoding, msg.step) == (64, 36, encoding, 64 * channels)
    assert msg.header.frame_id == "cam"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 345678901)
    img = np.frombuffer(msg.data, np.uint8).reshape(36, 64, channels)
    np.testing.assert_array_equal(img[..., :3], left.data[..., order])
    if channels == 4:
        assert (img[..., 3] == 255).all()


def test_depth_image():
    depth = _frames()[StreamId.LEFT_DEPTH]
    msg = _roundtrip(ImageConverter("bgra8").convert(depth))
    assert (msg.encoding, msg.step, msg.is_bigendian) == ("32FC1", 64 * 4, 0)
    np.testing.assert_array_equal(np.frombuffer(msg.data, "<f4").reshape(36, 64), depth.data)


def test_converter_follows_resolution_change():
    conv = ImageConverter("bgr8")
    conv.convert(_frames(64, 36)[StreamId.LEFT_RGB])
    msg = _roundtrip(conv.convert(_frames(32, 18)[StreamId.LEFT_RGB]))
    assert (msg.width, msg.height, len(msg.data)) == (32, 18, 32 * 18 * 3)


def test_camera_info():
    frames = _frames()
    k = frames[StreamId.LEFT_RGB].intrinsics
    left = camera_info(frames[StreamId.LEFT_RGB], "l")
    right = camera_info(frames[StreamId.RIGHT_RGB], "r", tx_baseline=0.05)
    assert left.distortion_model == "plumb_bob" and list(left.d) == [0.0] * 5
    assert list(left.k) == pytest.approx([k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1])
    assert list(left.r) == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert list(left.p) == pytest.approx([k.fx, 0, k.cx, 0, 0, k.fy, k.cy, 0, 0, 0, 1, 0])
    assert right.p[3] == pytest.approx(-k.fx * 0.05)
    assert (right.width, right.height, right.header.frame_id) == (64, 36, "r")


def test_fastdds_profile_default(monkeypatch):
    from godot_bridge_ros import bridge_node

    monkeypatch.delenv("FASTRTPS_DEFAULT_PROFILES_FILE", raising=False)
    monkeypatch.delenv("FASTDDS_DEFAULT_PROFILES_FILE", raising=False)
    bridge_node._default_fastdds_profile()
    path = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")
    if path is not None:  # None only when the package isn't installed (source-tree run)
        assert path.endswith("fastdds_large_data.xml") and os.path.exists(path)

    monkeypatch.setenv("FASTRTPS_DEFAULT_PROFILES_FILE", "/mine.xml")  # the user's choice wins
    bridge_node._default_fastdds_profile()
    assert os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] == "/mine.xml"


def test_node_republishes_fake_server():
    """End to end: fake server -> BridgeClient -> node -> subscriber."""
    from godot_bridge_ros.bridge_node import BridgeNode

    rclpy.init()
    srv = FakeServer(port=0, width=64, height=36, rate_hz=50).start()
    node = sub = None
    try:
        node = BridgeNode(parameter_overrides=[Parameter("port", value=srv.port)])
        sub = rclpy.create_node("test_sub")
        got = {}
        topics = {
            "left": "/zed/zed_node/left/image_rect_color",
            "right_info": "/zed/zed_node/right/camera_info",
            "depth": "/zed/zed_node/depth/depth_registered",
        }
        for key, topic in topics.items():
            typ = CameraInfo if key.endswith("info") else Image
            sub.create_subscription(typ, topic, lambda m, key=key: got.setdefault(key, m), qos_profile_sensor_data)
        node.start()
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        ex.add_node(sub)
        deadline = time.monotonic() + 10
        while len(got) < len(topics) and time.monotonic() < deadline:
            ex.spin_once(timeout_sec=0.05)
        assert set(got) == set(topics)
        assert got["left"].encoding == "rgb8" and got["left"].width == 64
        assert got["depth"].encoding == "32FC1"
        assert got["right_info"].p[3] < 0
        assert got["left"].header.frame_id == "zed_left_camera_optical_frame"
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if sub is not None:
            sub.destroy_node()
        srv.close()
        rclpy.shutdown()
