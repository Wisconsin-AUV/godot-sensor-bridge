"""Python client for the Godot sensor bridge (frame stream v0). Depends only on numpy."""

from .client import BridgeClient, Frame, FrameReader, FrameSet, SetAssembler
from .protocol import (
    DEFAULT_PORT,
    HEADER,
    Header,
    Intrinsics,
    PixelFormat,
    ProtocolError,
    StreamId,
    decode_header,
    encode_header,
    intrinsics_from_fov,
    seq_newer,
)

__all__ = [
    "BridgeClient",
    "DEFAULT_PORT",
    "Frame",
    "FrameReader",
    "FrameSet",
    "HEADER",
    "Header",
    "Intrinsics",
    "PixelFormat",
    "ProtocolError",
    "SetAssembler",
    "StreamId",
    "decode_header",
    "encode_header",
    "intrinsics_from_fov",
    "seq_newer",
]
__version__ = "0.1.0"
