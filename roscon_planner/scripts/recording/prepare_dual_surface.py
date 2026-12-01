"""Prepare the shared two-arm cell for paired surface-waypoint recording."""
import os
import runpy
from pathlib import Path

os.environ.setdefault("SHOWCASE_CAPTURE_DIR", "/tmp/dual-surface-gpu")
runpy.run_path(str(Path(__file__).with_name("prepare_dual_recording.py")))
