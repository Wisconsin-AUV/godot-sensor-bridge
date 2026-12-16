"""A stand-in for the Godot server: serves synthetic frame stream v0 frames.

Useful for developing and testing clients (the ROS node, SimSource) without Godot:

    python -m godot_bridge_client.fake_server --res 1280x720 --rate 30

The left image is a scrolling gradient with the seq number encoded in the first pixels,
the right image is the left one shifted by the disparity of a fronto-parallel plane, and
depth is that plane. It follows the same per-client "newest set wins" policy as the addon.
"""

from __future__ import annotations

import argparse
import socket
import threading
import time

import numpy as np

from .protocol import DEFAULT_PORT, Intrinsics, PixelFormat, StreamId, encode_header, intrinsics_from_fov


class _ClientSender:
    def __init__(self, sock: socket.socket, addr):
        self.sock, self.addr = sock, addr
        self._cond = threading.Condition()
        self._pending: list[bytes] | None = None
        self.alive = True
        self.sets_dropped = 0
        threading.Thread(target=self._run, daemon=True).start()

    def offer(self, messages: list[bytes]) -> None:
        with self._cond:
            if self._pending is not None:
                self.sets_dropped += 1
            self._pending = messages
            self._cond.notify()

    def close(self) -> None:
        self.alive = False
        with self._cond:
            self._cond.notify()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)  # wakes a sendall() blocked on a full buffer
        except OSError:
            pass
        self.sock.close()

    def _run(self) -> None:
        try:
            while self.alive:
                with self._cond:
                    while self._pending is None and self.alive:
                        self._cond.wait()
                    messages, self._pending = self._pending, None
                if messages:
                    for m in messages:
                        self.sock.sendall(m)
        except OSError:
            pass
        self.alive = False


class FakeServer:
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = DEFAULT_PORT,
        width: int = 640,
        height: int = 360,
        rate_hz: float = 30.0,
        fov_deg: float = 80.0,
        baseline_m: float = 0.05,
        plane_depth_m: float = 2.0,
    ):
        self.width, self.height, self.rate_hz = width, height, rate_hz
        self.k: Intrinsics = intrinsics_from_fov(width, height, fov_deg)
        self.baseline_m, self.plane_depth_m = baseline_m, plane_depth_m
        self._listener = socket.create_server((host, port), reuse_port=False)
        self.port = self._listener.getsockname()[1]
        self._clients: list[_ClientSender] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.seq = 0
        self._threads = [
            threading.Thread(target=self._accept_loop, daemon=True),
            threading.Thread(target=self._publish_loop, daemon=True),
        ]

    def start(self) -> FakeServer:
        for t in self._threads:
            t.start()
        return self

    def close(self) -> None:
        self._stop.set()
        # On Linux close() alone doesn't wake the thread blocked in accept(), and that
        # thread keeps the socket listening; shutdown() does wake it. macOS refuses
        # shutdown() on a listener but its close() already wakes accept().
        try:
            self._listener.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._listener.close()
        with self._lock:
            for c in self._clients:
                c.close()

    def __enter__(self) -> FakeServer:
        return self.start()

    def __exit__(self, *exc) -> None:
        self.close()

    @property
    def client_count(self) -> int:
        with self._lock:
            return sum(c.alive for c in self._clients)

    def make_set(self, seq: int, sim_time: float) -> list[bytes]:
        w, h = self.width, self.height
        x = np.arange(w, dtype=np.uint16)
        y = np.arange(h, dtype=np.uint16)[:, None]
        left = np.empty((h, w, 3), np.uint8)
        # Reduce the offset first: under numpy 2 a Python int that doesn't fit the
        # array's uint16 raises instead of wrapping.
        left[..., 0] = (x + ((seq * 4) & 0xFF)) & 0xFF
        left[..., 1] = (y * 255 // max(h - 1, 1)).astype(np.uint8)
        left[..., 2] = ((x[None, :] // 32 + y // 32) % 2) * 255
        left[0, :4, 0] = np.frombuffer(np.uint32(seq).tobytes(), np.uint8)
        disparity = int(round(self.k.fx * self.baseline_m / self.plane_depth_m))
        right = np.roll(left, -disparity, axis=1)
        depth = np.full((h, w), self.plane_depth_m, np.float32)
        out = []
        for sid, fmt, arr in (
            (StreamId.LEFT_RGB, PixelFormat.RGB8, left),
            (StreamId.RIGHT_RGB, PixelFormat.RGB8, right),
            (StreamId.LEFT_DEPTH, PixelFormat.DEPTH_F32, depth),
        ):
            out.append(encode_header(sid, seq, sim_time, w, h, fmt, self.k))
            out.append(arr.astype("<f4" if fmt == PixelFormat.DEPTH_F32 else np.uint8).tobytes())
        return out

    def _accept_loop(self) -> None:
        while not self._stop.is_set():
            try:
                sock, addr = self._listener.accept()
            except OSError:
                return
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self._lock:
                self._clients = [c for c in self._clients if c.alive]
                self._clients.append(_ClientSender(sock, addr))

    def _publish_loop(self) -> None:
        period = 1.0 / self.rate_hz
        t0 = time.monotonic()
        next_t = t0
        while not self._stop.is_set():
            messages = self.make_set(self.seq, next_t - t0)
            with self._lock:
                for c in self._clients:
                    if c.alive:
                        c.offer(messages)
            self.seq = (self.seq + 1) & 0xFFFFFFFF
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 to reach it from Docker")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--res", default="640x360")
    ap.add_argument("--rate", type=float, default=30.0)
    args = ap.parse_args()
    w, h = (int(v) for v in args.res.split("x"))
    with FakeServer(args.host, args.port, w, h, args.rate) as srv:
        print(f"fake frame server on {args.host}:{srv.port}, {w}x{h} @ {args.rate} Hz")
        try:
            while True:
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
