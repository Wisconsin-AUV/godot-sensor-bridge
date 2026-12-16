"""End-to-end correctness check of the Godot addon against geometry known in advance.

Runs the example's calibration scene (a wall at a known distance with markers at known
positions, a box in front of it) and checks, through the real TCP stream:
- depth on the wall and on the box face equals the true optical-z distance;
- the markers appear where the streamed intrinsics project them (rows not flipped);
- the right eye sees them shifted by the stereo disparity fx * baseline / Z;
- every stream of a set carries the same stamp;
- with the seq advancing every rendered frame, the seq drawn into each image (a row of
  black/white squares) equals the seq in its header, i.e. no frame is stamped with the
  pose of a neighbouring frame.

    python tools/check_calibration.py [--res 1280x720] [--msaa 2]
"""

from __future__ import annotations

import argparse
import sys
import time

import numpy as np

from _godot import launch

from godot_bridge_client import BridgeClient

DISTANCE = 3.0
MARKERS = [(1.2, 0.8), (-1.4, -0.6)]   # example.gd CALIB_MARKERS
BOX_FACE_Z = 1.5 - 0.2                 # box centred 1.5 m away, 0.4 m deep
BOX_CENTRE = (-0.6, 0.35)
BASELINE = 0.05
SEQ_BITS, SEQ_ROW_Y, SEQ_SPACING = 16, -1.2, 0.2   # example.gd


def decode_seq(rgb: np.ndarray, k: tuple[float, float, float, float]) -> int:
    fx, fy, cx, cy = k
    v = int(round(-fy * SEQ_ROW_Y / DISTANCE + cy))
    value = 0
    for i in range(SEQ_BITS):
        x = (i - (SEQ_BITS - 1) * 0.5) * SEQ_SPACING
        u = int(round(fx * x / DISTANCE + cx))
        if rgb[v, u].mean() > 127:
            value |= 1 << i
    return value


def marker_centroid(gray: np.ndarray, u0: float, v0: float, win: int = 60) -> tuple[float, float]:
    """Centroid of the dark pixels in a window around the expected position."""
    h, w = gray.shape
    x0, x1 = int(max(u0 - win, 0)), int(min(u0 + win, w))
    y0, y1 = int(max(v0 - win, 0)), int(min(v0 + win, h))
    patch = gray[y0:y1, x0:x1]
    ys, xs = np.nonzero(patch < 64)
    if len(xs) == 0:
        return float("nan"), float("nan")
    return xs.mean() + x0, ys.mean() + y0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--port", type=int, default=9311)
    ap.add_argument("--msaa", default="0")
    args = ap.parse_args()

    # A pose rate far above the frame rate gives every rendered frame its own seq.
    proc = launch(f"--res={args.res}", f"--port={args.port}", "--scene=calib", f"--msaa={args.msaa}",
                  "--rate=1000", "--quit-after-sec=25")
    failures = []

    def check(name: str, ok: bool, detail: str) -> None:
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")
        if not ok:
            failures.append(name)

    try:
        with BridgeClient("127.0.0.1", args.port) as client:
            fs = None
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                fs = client.get(timeout=1.0)
                # Skip the first frames: shaders may still be compiling.
                if fs is not None and fs.seq >= 0 and client.sets_received > 10:
                    break
            if fs is None:
                print("FAIL  no frames received")
                return 1
            mismatches, checked = [], 0
            t_end = time.monotonic() + 3.0
            while time.monotonic() < t_end:
                s = client.get(timeout=1.0)
                if s is None:
                    continue
                checked += 1
                for sid in (0, 1):
                    drawn = decode_seq(s[sid].data, s[sid].intrinsics.as_tuple())
                    if drawn != s.seq & 0xFFFF:
                        mismatches.append((sid, s.seq, drawn))
    finally:
        proc.terminate()
        proc.wait(timeout=10)

    fx, fy, cx, cy = fs.k
    left, right, depth = fs.left, fs.right, fs.depth
    h, w = depth.shape
    print(f"set seq={fs.seq} {w}x{h} k=({fx:.3f}, {fy:.3f}, {cx:.2f}, {cy:.2f})")

    check("image content matches its seq", checked > 30 and not mismatches,
          f"{checked} sets, mismatches (stream, header seq, drawn seq): {mismatches[:5]}")
    stamps = {(f.seq, f.sim_time) for f in fs.frames.values()}
    check("one stamp per set", len(stamps) == 1, str(stamps))

    # A wall pixel away from the markers and the box.
    wall = depth[int(cy + 0.1 * h) : int(cy + 0.15 * h), int(cx + 0.05 * w) : int(cx + 0.1 * w)]
    err = np.abs(wall - DISTANCE).max()
    check("wall depth", err < 1e-3, f"max |depth - {DISTANCE}| = {err * 1000:.4f} mm")

    bu = fx * BOX_CENTRE[0] / BOX_FACE_Z + cx
    bv = -fy * BOX_CENTRE[1] / BOX_FACE_Z + cy
    box = depth[int(bv) - 5 : int(bv) + 5, int(bu) - 5 : int(bu) + 5]
    err = np.abs(box - BOX_FACE_Z).max()
    check("box face depth", err < 1e-3, f"max |depth - {BOX_FACE_Z}| = {err * 1000:.4f} mm at ({bu:.0f}, {bv:.0f})")
    r, g, b = left[int(bv), int(bu)]
    check("box is red (top left, not flipped)", r > 200 and g < 60 and b < 60, f"rgb=({r}, {g}, {b})")

    gl = left.mean(axis=2)
    gr = right.mean(axis=2)
    for i, (x, y) in enumerate(MARKERS):
        u = fx * x / DISTANCE + cx
        v = -fy * y / DISTANCE + cy
        mu, mv = marker_centroid(gl, u, v)
        e = np.hypot(mu - u, mv - v)
        check(f"marker {i} left projection", e < 0.5, f"expected ({u:.2f}, {v:.2f}) got ({mu:.2f}, {mv:.2f}), err {e:.3f} px")
        disp = fx * BASELINE / DISTANCE
        ru, rv = marker_centroid(gr, u - disp, v)
        de = abs((mu - ru) - disp)
        check(f"marker {i} stereo disparity", de < 0.5 and abs(rv - mv) < 0.5,
              f"expected {disp:.2f} px got {mu - ru:.2f} px, dv {rv - mv:.3f}")

    print("all checks passed" if not failures else f"{len(failures)} check(s) failed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
