"""Clients for frame stream v0.

`FrameReader` is the low-level blocking reader over one socket. `BridgeClient` is what most
code wants: a background thread that keeps the socket drained, reconnects, pairs streams by
`seq`, and hands out only the newest complete set.
"""

from __future__ import annotations

import socket
import threading
import time
from collections.abc import Iterable
from dataclasses import dataclass, field

import numpy as np

from .protocol import (
    DEFAULT_PORT,
    HEADER_SIZE,
    Header,
    Intrinsics,
    ProtocolError,
    StreamId,
    decode_header,
    payload_to_array,
    seq_newer,
)


@dataclass
class Frame:
    header: Header
    data: np.ndarray
    recv_time: float  # time.monotonic() when the last byte arrived

    @property
    def stream_id(self) -> int:
        return self.header.stream_id

    @property
    def seq(self) -> int:
        return self.header.seq

    @property
    def sim_time(self) -> float:
        return self.header.sim_time

    @property
    def intrinsics(self) -> Intrinsics:
        return self.header.intrinsics


@dataclass
class FrameSet:
    """All streams rendered from one frame, i.e. sharing one `seq`."""

    seq: int
    sim_time: float
    frames: dict[int, Frame] = field(default_factory=dict)

    @property
    def recv_time(self) -> float:
        return max(f.recv_time for f in self.frames.values())

    def __getitem__(self, stream_id: int) -> Frame:
        return self.frames[stream_id]

    def __contains__(self, stream_id: int) -> bool:
        return stream_id in self.frames

    @property
    def left(self) -> np.ndarray:
        """Left RGB, HxWx3 uint8."""
        return self.frames[StreamId.LEFT_RGB].data

    @property
    def right(self) -> np.ndarray:
        return self.frames[StreamId.RIGHT_RGB].data

    @property
    def depth(self) -> np.ndarray:
        """Depth registered to the left image, HxW float32 metres along optical z."""
        return self.frames[StreamId.LEFT_DEPTH].data

    def left_bgr(self) -> np.ndarray:
        """Left image in OpenCV channel order (a contiguous copy)."""
        return np.ascontiguousarray(self.left[:, :, ::-1])

    @property
    def k(self) -> tuple[float, float, float, float]:
        """(fx, fy, cx, cy) of the left image."""
        return self.frames[StreamId.LEFT_RGB].intrinsics.as_tuple()


class FrameReader:
    """Reads messages from a connected socket. Blocking; not thread-safe."""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        self._hdr = bytearray(HEADER_SIZE)

    def _read_exact(self, buf: bytearray) -> None:
        view = memoryview(buf)
        got = 0
        while got < len(buf):
            n = self.sock.recv_into(view[got:])
            if n == 0:
                raise ConnectionError("server closed the connection")
            got += n

    def read(self) -> Frame:
        self._read_exact(self._hdr)
        header = decode_header(self._hdr)
        # Fresh buffer per frame: the array handed out must stay valid after the next read.
        payload = bytearray(header.payload_len)
        self._read_exact(payload)
        return Frame(header, payload_to_array(header, payload), time.monotonic())

    def __iter__(self):
        while True:
            yield self.read()


class SetAssembler:
    """Pairs frames by `seq` into complete sets of the required streams."""

    def __init__(self, required: Iterable[int], max_pending: int = 8):
        self.required = frozenset(int(s) for s in required)
        self.max_pending = max_pending
        self._pending: dict[int, FrameSet] = {}
        self._last_seq: int | None = None

    def add(self, frame: Frame) -> FrameSet | None:
        """Returns a set when `frame` completes one."""
        if frame.stream_id not in self.required:
            return None
        seq = frame.seq
        # A set older than the last completed one can never be the newest any more.
        # A big jump backwards means the server restarted, so start over instead.
        if self._last_seq is not None and not seq_newer(seq, self._last_seq):
            if ((self._last_seq - seq) & 0xFFFFFFFF) < 1000:
                return None
            self._pending.clear()
            self._last_seq = None
        fs = self._pending.get(seq)
        if fs is None:
            fs = self._pending[seq] = FrameSet(seq, frame.sim_time)
        fs.frames[frame.stream_id] = frame
        if self.required.issubset(fs.frames):
            self._last_seq = seq
            for s in [s for s in self._pending if not seq_newer(s, seq)]:
                del self._pending[s]
            return fs
        while len(self._pending) > self.max_pending:
            del self._pending[next(iter(self._pending))]
        return None


class BridgeClient:
    """Background client that always holds the newest complete frame set.

    >>> with BridgeClient("127.0.0.1", 9200) as client:
    ...     fs = client.get(timeout=2.0)
    ...     bgr, depth, k = fs.left_bgr(), fs.depth, fs.k
    """

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = DEFAULT_PORT,
        streams: Iterable[int] = (StreamId.LEFT_RGB, StreamId.RIGHT_RGB, StreamId.LEFT_DEPTH),
        reconnect_interval: float = 0.5,
        connect_timeout: float = 2.0,
    ):
        self.host, self.port = host, port
        self.streams = tuple(int(s) for s in streams)
        self.reconnect_interval = reconnect_interval
        self.connect_timeout = connect_timeout

        self._cond = threading.Condition()
        self._latest: FrameSet | None = None
        self._latest_taken = True
        self._sock: socket.socket | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.connected = False
        self.last_error: str | None = None
        self.sets_received = 0
        self.sets_dropped = 0  # complete sets replaced before anyone took them
        self.frames_received: dict[int, int] = {}

    def start(self) -> BridgeClient:
        if self._thread is None:
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="godot-bridge-client", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        with self._cond:
            self._cond.notify_all()

    def __enter__(self) -> BridgeClient:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    def get(self, timeout: float | None = None) -> FrameSet | None:
        """Newest complete set that hasn't been returned yet; waits up to `timeout`.

        Returns None on timeout. Sets that arrived while nobody was calling `get` are
        skipped, so the result is never stale.
        """
        deadline = None if timeout is None else time.monotonic() + timeout
        with self._cond:
            while self._latest_taken:
                if self._stop.is_set():
                    return None
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0:
                    return None
                self._cond.wait(remaining)
            self._latest_taken = True
            return self._latest

    def peek(self) -> FrameSet | None:
        """Newest complete set, whether or not it was returned before."""
        with self._cond:
            return self._latest

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout)
            except OSError as e:
                self.last_error = f"connect: {e}"
                self._stop.wait(self.reconnect_interval)
                continue
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # A big receive buffer lets the kernel absorb a whole set while we're busy.
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16 << 20)
            except OSError:
                pass
            self._sock = sock
            self.connected = True
            self.last_error = None
            try:
                self._read_loop(FrameReader(sock))
            except (OSError, ConnectionError, ProtocolError) as e:
                if not self._stop.is_set():
                    self.last_error = f"{type(e).__name__}: {e}"
            finally:
                self.connected = False
                self._sock = None
                sock.close()
            self._stop.wait(self.reconnect_interval)

    def _read_loop(self, reader: FrameReader) -> None:
        assembler = SetAssembler(self.streams)
        while not self._stop.is_set():
            frame = reader.read()
            self.frames_received[frame.stream_id] = self.frames_received.get(frame.stream_id, 0) + 1
            fs = assembler.add(frame)
            if fs is None:
                continue
            with self._cond:
                if not self._latest_taken:
                    self.sets_dropped += 1
                self._latest = fs
                self._latest_taken = False
                self.sets_received += 1
                self._cond.notify_all()
