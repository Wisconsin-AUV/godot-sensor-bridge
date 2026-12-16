"""Connect to a frame stream server and print what arrives, once per second.

    python -m godot_bridge_client --host 127.0.0.1 --port 9200 --seconds 10
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from . import BridgeClient, DEFAULT_PORT


def main() -> None:
    ap = argparse.ArgumentParser(description="Print frame stream rates.")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--streams", default="0,1,2", help="stream ids that make up one set")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after this long (0 = forever)")
    ap.add_argument("--save", metavar="FILE.npz", help="save the first complete set and continue")
    args = ap.parse_args()

    streams = [int(s) for s in args.streams.split(",") if s]
    client = BridgeClient(args.host, args.port, streams=streams).start()
    t_start = time.monotonic()
    win_t0, win_sets, win_bytes, win_gaps = t_start, 0, 0, 0
    total_sets = 0
    last_seq = None
    saved = False
    try:
        while args.seconds <= 0 or time.monotonic() - t_start < args.seconds:
            fs = client.get(timeout=0.25)
            now = time.monotonic()
            if fs is not None:
                total_sets += 1
                win_sets += 1
                win_bytes += sum(f.data.nbytes for f in fs.frames.values())
                if last_seq is not None and ((fs.seq - last_seq) & 0xFFFFFFFF) > 1:
                    win_gaps += 1
                last_seq = fs.seq
                if args.save and not saved:
                    np.savez(args.save, seq=fs.seq, sim_time=fs.sim_time,
                             **{f"stream{sid}": f.data for sid, f in fs.frames.items()},
                             **{f"k{sid}": np.array(f.intrinsics.as_tuple()) for sid, f in fs.frames.items()})
                    print(f"saved set seq={fs.seq} to {args.save}")
                    saved = True
            if now - win_t0 >= 1.0:
                dt = now - win_t0
                if not client.connected and win_sets == 0:
                    print(f"waiting for {args.host}:{args.port} ({client.last_error})")
                else:
                    latest = client.peek()
                    desc = ""
                    if latest is not None:
                        shapes = " ".join(f"{sid}:{'x'.join(map(str, f.data.shape))}" for sid, f in sorted(latest.frames.items()))
                        desc = f"seq={latest.seq} sim_time={latest.sim_time:.3f} [{shapes}]"
                    print(f"{win_sets / dt:5.1f} sets/s  {win_bytes / dt / 1e6:6.1f} MB/s  "
                          f"seq gaps={win_gaps}  {desc}")
                win_t0, win_sets, win_bytes, win_gaps = now, 0, 0, 0
    except KeyboardInterrupt:
        pass
    finally:
        client.close()
    elapsed = time.monotonic() - t_start
    print(f"total: {total_sets} sets in {elapsed:.1f} s = {total_sets / max(elapsed, 1e-9):.2f} sets/s")


if __name__ == "__main__":
    main()
