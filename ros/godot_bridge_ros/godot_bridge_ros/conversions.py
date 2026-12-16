"""Frame stream frames -> sensor_msgs, without per-pixel Python work.

Kept free of node and socket code so it can be tested on its own.
"""

from __future__ import annotations

import array

import numpy as np
from builtin_interfaces.msg import Time
from godot_bridge_client import Frame, PixelFormat
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, Image

RGB_ENCODINGS = ("rgb8", "bgr8", "bgra8")


def stamp_from_sim_time(sim_time: float) -> Time:
    ns = int(round(sim_time * 1e9))
    sec, nanosec = divmod(ns, 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def _direct_buffer_works() -> bool:
    """Whether a message's uint8[] field may hold any buffer instead of an array.array.

    The generated `data` setter only skips its per-element validation for array.array,
    which would force a full copy of every frame into one. But the C conversion that
    runs on publish (Humble and later) reads the field through the buffer protocol, so
    it copies straight out of a numpy array or bytearray if we store it in `_data`,
    bypassing the setter. That relies on generated-code internals, so check it actually
    produces the same bytes on the wire before trusting it.
    """
    payload = bytes(range(7))
    try:
        direct = Image(width=7, height=1, step=7, encoding="mono8")
        direct._data = np.frombuffer(payload, np.uint8)
        reference = Image(width=7, height=1, step=7, encoding="mono8")
        reference.data = array.array("B", payload)
        return serialize_message(direct) == serialize_message(reference)
    except Exception:
        return False


DIRECT_BUFFER = _direct_buffer_works()


def set_image_data(msg: Image, buf: np.ndarray) -> None:
    """Point `msg.data` at a C-contiguous array, without copying it if possible.

    With the direct path the array is referenced, not copied, so it must not be
    modified until the message has been published (publish() copies it).
    """
    if DIRECT_BUFFER:
        msg._data = buf
    else:
        a = array.array("B")
        a.frombytes(buf)  # one memcpy; the slow path is the setter on anything else
        msg.data = a


class ImageConverter:
    """Fills one reusable Image message per stream.

    Holds the output buffer for channel-reordering encodings so a frame costs one
    vectorised pass and no allocation. Not thread-safe; use one per publishing thread.
    """

    def __init__(self, rgb_encoding: str = "rgb8", frame_id: str = ""):
        if rgb_encoding not in RGB_ENCODINGS:
            raise ValueError(f"rgb_encoding must be one of {RGB_ENCODINGS}, got {rgb_encoding!r}")
        self.rgb_encoding = rgb_encoding
        self.msg = Image()
        self.msg.header.frame_id = frame_id
        self.msg.is_bigendian = 0  # the payload is little-endian whatever the host is
        self._out: np.ndarray | None = None

    def convert(self, frame: Frame) -> Image:
        h = frame.header
        msg = self.msg
        msg.header.stamp = stamp_from_sim_time(h.sim_time)
        msg.height, msg.width = h.height, h.width
        if h.format == PixelFormat.DEPTH_F32:
            msg.encoding = "32FC1"
            msg.step = h.width * 4
            buf = frame.data
        elif h.format == PixelFormat.RGB8:
            buf = self._rgb(frame.data)
            msg.encoding = self.rgb_encoding
            msg.step = h.width * buf.shape[2]
        else:  # decode_header rejects unknown formats, so only a new protocol version gets here
            raise ValueError(f"unsupported pixel format {h.format!r}")
        set_image_data(msg, buf)
        return msg

    def _rgb(self, rgb: np.ndarray) -> np.ndarray:
        if self.rgb_encoding == "rgb8":
            return rgb
        height, width, _ = rgb.shape
        channels = 3 if self.rgb_encoding == "bgr8" else 4
        out = self._out
        if out is None or out.shape != (height, width, channels):
            out = self._out = np.empty((height, width, channels), np.uint8)
            if channels == 4:
                out[..., 3] = 255  # never written again
        # Per-channel copies are faster than one rgb[..., ::-1] copy (whose 3-byte
        # negative-stride inner loop numpy handles poorly) and work for both layouts.
        out[..., 0] = rgb[..., 2]
        out[..., 1] = rgb[..., 1]
        out[..., 2] = rgb[..., 0]
        return out


def camera_info(frame: Frame, frame_id: str = "", tx_baseline: float = 0.0) -> CameraInfo:
    """CameraInfo for an ideal rectified pinhole stream.

    `tx_baseline` is this camera's offset along the stereo baseline from the reference
    (left) camera, in metres: 0 for the left camera and anything registered to it, the
    baseline for the right camera. P[0,3] = Tx = -fx * baseline is the ROS convention
    stereo_image_proc and friends read the baseline from.
    """
    h = frame.header
    fx, fy, cx, cy = h.intrinsics.as_tuple()
    msg = CameraInfo()
    msg.header.stamp = stamp_from_sim_time(h.sim_time)
    msg.header.frame_id = frame_id
    msg.width, msg.height = h.width, h.height
    msg.distortion_model = "plumb_bob"
    msg.d = [0.0] * 5
    msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [fx, 0.0, cx, -fx * tx_baseline, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg
