"""Frame stream v0 wire format. See docs/PROTOCOL.md in the repo."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

MAGIC = b"WFRM"
VERSION = 0
HEADER = struct.Struct("<4sHHIdHHB3xI4f")
HEADER_SIZE = HEADER.size  # 48
DEFAULT_PORT = 9200


class StreamId(IntEnum):
    """Stream ids for a stereo camera. Servers may register other ids."""

    LEFT_RGB = 0
    RIGHT_RGB = 1
    LEFT_DEPTH = 2


class PixelFormat(IntEnum):
    RGB8 = 0
    DEPTH_F32 = 1


_BYTES_PER_PIXEL = {PixelFormat.RGB8: 3, PixelFormat.DEPTH_F32: 4}


class ProtocolError(ValueError):
    """The byte stream is not frame stream v0. The connection can't be resynced."""


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    def as_tuple(self) -> tuple[float, float, float, float]:
        return (self.fx, self.fy, self.cx, self.cy)

    def matrix(self) -> np.ndarray:
        """3x3 camera matrix K."""
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )


@dataclass(frozen=True)
class Header:
    stream_id: int
    seq: int
    sim_time: float
    width: int
    height: int
    format: PixelFormat
    payload_len: int
    intrinsics: Intrinsics


def payload_size(fmt: int, width: int, height: int) -> int:
    return width * height * _BYTES_PER_PIXEL[PixelFormat(fmt)]


def decode_header(buf: bytes | bytearray | memoryview) -> Header:
    magic, version, stream_id, seq, sim_time, w, h, fmt, plen, fx, fy, cx, cy = HEADER.unpack(buf)
    if magic != MAGIC:
        raise ProtocolError(f"bad magic {magic!r}")
    if version != VERSION:
        raise ProtocolError(f"unsupported frame stream version {version}")
    try:
        pix = PixelFormat(fmt)
    except ValueError:
        raise ProtocolError(f"unknown pixel format {fmt}") from None
    # A mismatch here means the sender and we disagree about the layout, and every
    # following byte would be misread, so refuse instead of guessing.
    if plen != payload_size(pix, w, h):
        raise ProtocolError(f"payload_len {plen} != {w}x{h} {pix.name}")
    return Header(stream_id, seq, sim_time, w, h, pix, plen, Intrinsics(fx, fy, cx, cy))


def encode_header(
    stream_id: int,
    seq: int,
    sim_time: float,
    width: int,
    height: int,
    fmt: int,
    intrinsics: Intrinsics,
) -> bytes:
    return HEADER.pack(
        MAGIC,
        VERSION,
        stream_id,
        seq & 0xFFFFFFFF,
        sim_time,
        width,
        height,
        int(fmt),
        payload_size(fmt, width, height),
        *intrinsics.as_tuple(),
    )


def payload_to_array(header: Header, payload: bytearray | bytes) -> np.ndarray:
    """View the payload as HxWx3 uint8 (RGB8) or HxW float32 (DEPTH_F32), without copying."""
    if header.format == PixelFormat.RGB8:
        return np.frombuffer(payload, dtype=np.uint8).reshape(header.height, header.width, 3)
    return np.frombuffer(payload, dtype="<f4").reshape(header.height, header.width)


def seq_newer(a: int, b: int) -> bool:
    """Wrap-aware `a > b` for u32 sequence numbers."""
    d = (a - b) & 0xFFFFFFFF
    return d != 0 and d < 0x80000000


def intrinsics_from_fov(width: int, height: int, fov_deg: float, vertical: bool = True) -> Intrinsics:
    """Square-pixel pinhole intrinsics for a symmetric frustum, as Godot's Camera3D renders it."""
    import math

    half = math.tan(math.radians(fov_deg) / 2.0)
    f = (height / 2.0) / half if vertical else (width / 2.0) / half
    return Intrinsics(f, f, (width - 1) / 2.0, (height - 1) / 2.0)
