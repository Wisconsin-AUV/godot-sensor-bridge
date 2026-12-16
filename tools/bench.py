"""Benchmarks for the Godot addon + Python client, run against the example project.

    python tools/bench.py frametime [--res 1280x720] [--seconds 10] [--vsync]
    python tools/bench.py latency   [--res 1280x720] [--seconds 10] [--rate 30]

frametime: the example renders with streaming disabled, then enabled, with a client
draining the stream. Reports the frame-time distribution of both phases. Without --vsync
the renderer runs uncapped, so any cost the streaming adds shows up in the frame time
instead of hiding in vsync slack.

latency: plays the role of a simulator. Sends pose datagrams at --rate with a seq and
records when each was sent; the example renders each pose and streams it. Latency is the
time from sending a pose to the Python client holding the complete set rendered from it,
so it includes waiting for the next rendered frame, the GPU readback and the network.
"""

from __future__ import annotations

import argparse
import json
import socket
import statistics
import struct
import sys
import tempfile
import threading
import time
from pathlib import Path

from _godot import launch

from godot_bridge_client import BridgeClient


def pct(values: list[float], q: float) -> float:
    s = sorted(values)
    return s[min(int(len(s) * q), len(s) - 1)]


def frametime(args) -> int:
    log = Path(tempfile.mkstemp(suffix=".log")[1])
    user = [f"--res={args.res}", f"--port={args.port}", f"--bench={args.seconds}"]
    if not args.vsync:
        user.append("--no-vsync")
    if args.fps:
        user.append(f"--fps={args.fps}")
    proc = launch(*user, log_path=log)
    with BridgeClient("127.0.0.1", args.port) as client:
        recv_times = []
        while proc.poll() is None:
            fs = client.get(timeout=0.5)
            if fs is not None:
                recv_times.append(fs.recv_time)
        # Only the streaming-on phase: the last run of sets without a gap (warmup also
        # streams, then the off phase leaves a hole).
        start = 0
        for i in range(1, len(recv_times)):
            if recv_times[i] - recv_times[i - 1] > 1.0:
                start = i
        on_times = recv_times[start:]
        span = on_times[-1] - on_times[0] if len(on_times) > 1 else 0.0
        rate = (len(on_times) - 1) / span if span > 0 else 0.0
    phases = {}
    for line in log.read_text().splitlines():
        if line.startswith("[bench] "):
            d = json.loads(line[len("[bench] "):])
            phases[d["phase"]] = d
    if set(phases) != {"off", "on"}:
        print(log.read_text())
        return 1
    print(f"frame time, {args.res}, {'vsync' if args.vsync else 'uncapped'}:")
    for name in ("off", "on"):
        d = phases[name]
        print(f"  streaming {name:3s}: mean {d['mean_ms']:6.2f} ms  p50 {d['p50_ms']:6.2f}  "
              f"p95 {d['p95_ms']:6.2f}  p99 {d['p99_ms']:6.2f}  ({d['frames']} frames)")
    on, off = phases["on"], phases["off"]
    st = on["stats"]
    print(f"  delta: mean {on['mean_ms'] - off['mean_ms']:+.2f} ms, p99 {on['p99_ms'] - off['p99_ms']:+.2f} ms")
    print(f"  main thread per capture: {st['mean_main_thread_usec']:.0f} us; "
          f"readback latency {st['mean_readback_latency_frames']:.1f} frames; "
          f"client got {rate:.1f} sets/s")
    print(f"  server: {st['captures']} captures ({st['captures_issued_late']} issued late), {st['sets_completed']} sets, "
          f"{st['sets_abandoned']} abandoned, clients {st['clients']}")
    return 0


def latency(args) -> int:
    pose_port = args.port + 1
    proc = launch(f"--res={args.res}", f"--port={args.port}", f"--pose-udp={pose_port}",
                  *([f"--fps={args.fps}"] if args.fps else []),
                  *(["--no-vsync"] if args.no_vsync else []))
    sent: dict[int, float] = {}
    stop = threading.Event()

    def sender() -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        period = 1.0 / args.rate
        seq, t_next = 1, time.monotonic()
        while not stop.is_set():
            t = seq * period
            # Slow circle so consecutive frames differ, like a moving vehicle.
            pkt = struct.pack("<4sI8d", b"WAUV", seq, t, 2.0 * time.monotonic() % 1, 0.0, 1.0,
                              1.0, 0.0, 0.0, 0.0)
            sent[seq] = time.monotonic()
            sock.sendto(pkt, ("127.0.0.1", pose_port))
            seq += 1
            t_next += period
            stop.wait(max(0.0, t_next - time.monotonic()))

    lat: list[float] = []
    xfer: list[float] = []
    try:
        threading.Thread(target=sender, daemon=True).start()
        with BridgeClient("127.0.0.1", args.port) as client:
            warm_until = time.monotonic() + 3.0
            end = warm_until + args.seconds
            n = 0
            while time.monotonic() < end:
                fs = client.get(timeout=1.0)
                if fs is None or fs.seq not in sent:
                    continue
                if fs.recv_time >= warm_until:
                    lat.append((fs.recv_time - sent[fs.seq]) * 1000.0)
                    first = min(f.recv_time for f in fs.frames.values())
                    xfer.append((fs.recv_time - first) * 1000.0)
                    n += 1
            dropped = client.sets_dropped
    finally:
        stop.set()
        proc.terminate()
        proc.wait(timeout=10)
    if not lat:
        print("no frames received")
        return 1
    print(f"pose -> python client latency, {args.res}, poses at {args.rate:.0f} Hz, "
          f"render {'at ' + str(args.fps) + ' fps' if args.fps else 'at display rate'}:")
    print(f"  {len(lat)} sets in {args.seconds:.0f} s = {len(lat) / args.seconds:.1f} sets/s, "
          f"{dropped} dropped by the client")
    print(f"  mean {statistics.mean(lat):.1f} ms  p50 {pct(lat, 0.5):.1f}  p95 {pct(lat, 0.95):.1f}  "
          f"max {max(lat):.1f}")
    print(f"  of which receiving the set after its first stream arrived: mean {statistics.mean(xfer):.1f} ms")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=["frametime", "latency"])
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--port", type=int, default=9320)
    ap.add_argument("--vsync", action="store_true", help="frametime: keep vsync on")
    ap.add_argument("--rate", type=float, default=30.0, help="latency: pose rate in Hz")
    ap.add_argument("--fps", type=int, default=0, help="cap the renderer's frame rate")
    ap.add_argument("--no-vsync", action="store_true", help="latency: render without vsync")
    args = ap.parse_args()
    return frametime(args) if args.mode == "frametime" else latency(args)


if __name__ == "__main__":
    sys.exit(main())
