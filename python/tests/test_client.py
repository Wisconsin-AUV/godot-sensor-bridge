import socket
import struct
import threading
import time

import numpy as np
import pytest

from godot_bridge_client import (
    HEADER,
    BridgeClient,
    FrameReader,
    Intrinsics,
    PixelFormat,
    ProtocolError,
    SetAssembler,
    StreamId,
    decode_header,
    encode_header,
    seq_newer,
)
from godot_bridge_client.client import Frame
from godot_bridge_client.fake_server import FakeServer
from godot_bridge_client.protocol import payload_to_array

K = Intrinsics(500.0, 500.0, 319.5, 179.5)


def test_header_layout_matches_spec():
    assert HEADER.size == 48
    raw = encode_header(2, 7, 1.5, 640, 360, PixelFormat.DEPTH_F32, K)
    assert raw[:4] == b"WFRM"
    assert struct.unpack_from("<I", raw, 28)[0] == 640 * 360 * 4  # payload_len offset
    h = decode_header(raw)
    assert (h.stream_id, h.seq, h.sim_time, h.width, h.height) == (2, 7, 1.5, 640, 360)
    assert h.format is PixelFormat.DEPTH_F32
    assert h.intrinsics == K


def test_header_rejects_garbage():
    raw = bytearray(encode_header(0, 1, 0.0, 4, 4, PixelFormat.RGB8, K))
    raw[0:4] = b"XXXX"
    with pytest.raises(ProtocolError):
        decode_header(raw)
    bad_len = HEADER.pack(b"WFRM", 0, 0, 1, 0.0, 4, 4, 0, 47, *K.as_tuple())
    with pytest.raises(ProtocolError):
        decode_header(bad_len)


def test_seq_wraps():
    assert seq_newer(0, 0xFFFFFFFF)
    assert not seq_newer(0xFFFFFFFF, 0)
    assert not seq_newer(5, 5)


def _frame(sid, seq, fmt=PixelFormat.RGB8):
    h = decode_header(encode_header(sid, seq, seq / 30.0, 2, 2, fmt, K))
    return Frame(h, payload_to_array(h, bytearray(h.payload_len)), time.monotonic())


def test_assembler_pairs_by_seq_and_drops_older():
    a = SetAssembler([0, 1, 2])
    assert a.add(_frame(0, 10)) is None
    assert a.add(_frame(0, 11)) is None
    assert a.add(_frame(1, 11)) is None
    fs = a.add(_frame(2, 11, PixelFormat.DEPTH_F32))
    assert fs is not None and fs.seq == 11 and set(fs.frames) == {0, 1, 2}
    # seq 10 can no longer complete
    assert a.add(_frame(1, 10)) is None
    assert a.add(_frame(2, 10, PixelFormat.DEPTH_F32)) is None


def test_assembler_resyncs_after_server_restart():
    a = SetAssembler([0])
    assert a.add(_frame(0, 50000)).seq == 50000
    assert a.add(_frame(0, 3)).seq == 3


def test_assembler_ignores_unrequested_streams():
    a = SetAssembler([0])
    assert a.add(_frame(1, 1)) is None
    assert a.add(_frame(0, 1)) is not None


def test_fake_server_runs_past_small_seq():
    srv = FakeServer(port=0, width=8, height=4)
    try:
        for seq in (16384, 0xFFFFFFFF):  # seq * 4 no longer fits a uint16 / a u32
            assert len(srv.make_set(seq, 0.0)) == 6
    finally:
        srv.close()


def test_client_against_fake_server():
    with FakeServer(port=0, width=64, height=48, rate_hz=60.0) as srv:
        with BridgeClient("127.0.0.1", srv.port) as client:
            fs = client.get(timeout=3.0)
            assert fs is not None
            assert fs.left.shape == (48, 64, 3) and fs.left.dtype == np.uint8
            assert fs.depth.shape == (48, 64) and fs.depth.dtype == np.float32
            assert np.allclose(fs.depth, srv.plane_depth_m)
            assert fs.left_bgr()[0, 0, 2] == fs.left[0, 0, 0]
            # the fake server writes seq into the first four red bytes
            assert int.from_bytes(fs.left[0, :4, 0].tobytes(), "little") == fs.seq
            assert np.allclose(fs.k, srv.k.as_tuple())  # f32 on the wire
            nxt = client.get(timeout=3.0)
            assert nxt is not None and seq_newer(nxt.seq, fs.seq)


def test_get_never_returns_stale_sets():
    with FakeServer(port=0, width=32, height=16, rate_hz=200.0) as srv:
        with BridgeClient("127.0.0.1", srv.port) as client:
            assert client.get(timeout=3.0) is not None
            time.sleep(0.3)  # many sets arrive while nobody is asking
            fs = client.get(timeout=1.0)
            assert fs is not None
            assert ((srv.seq - fs.seq) & 0xFFFFFFFF) < 10
            assert client.sets_dropped > 0


def test_client_reconnects():
    with FakeServer(port=0, width=16, height=8, rate_hz=60.0) as srv:
        port = srv.port
        with BridgeClient("127.0.0.1", port, reconnect_interval=0.1) as client:
            assert client.get(timeout=3.0) is not None
            srv.close()
            time.sleep(0.3)
            assert not client.connected
            with FakeServer(port=port, width=16, height=8, rate_hz=60.0):
                assert client.get(timeout=3.0) is not None


def test_slow_reader_gets_whole_sets():
    """A reader that falls behind must still see complete, in-order sets."""
    with FakeServer(port=0, width=320, height=240, rate_hz=120.0) as srv:
        sock = socket.create_connection(("127.0.0.1", srv.port))
        reader = FrameReader(sock)
        seen = []
        for _ in range(30):
            f = reader.read()
            seen.append((f.seq, f.stream_id))
            time.sleep(0.01)
        sock.close()
    for i in range(0, len(seen) - 2, 3):
        group = seen[i:i + 3]
        if len(group) == 3:
            assert [s for _, s in group] == [0, 1, 2]
            assert len({q for q, _ in group}) == 1
