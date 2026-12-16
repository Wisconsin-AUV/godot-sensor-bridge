"""Launch the example project for the tools in this directory."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "python" / "src"))


def godot_binary() -> str:
    exe = os.environ.get("GODOT") or shutil.which("godot")
    if not exe:
        sys.exit("godot not found: put it on PATH or set GODOT=/path/to/godot")
    return exe


def launch(*user_args: str, log_path: Path | None = None) -> subprocess.Popen:
    out = open(log_path, "w") if log_path else subprocess.DEVNULL
    return subprocess.Popen(
        [godot_binary(), "--path", str(REPO), "--", *user_args],
        stdout=out, stderr=subprocess.STDOUT,
    )
