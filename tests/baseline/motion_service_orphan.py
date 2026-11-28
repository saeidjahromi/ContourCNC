"""Explicit mock owner used to verify cleanup after an actual parent exit."""
import json
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'tests')]
from contourcnc.motion_service import MotionServiceBackend
from motion_service_fixture import mock_backend
from test_motion_service import commission


if __name__=='__main__':
    backend=MotionServiceBackend(_backend_factory=mock_backend,diagnostic_directory=sys.argv[1])
    commission(backend)
    print(json.dumps(dict(child_pid=backend.service_pid)),flush=True)
    os._exit(0)  # Bypass atexit/normal close to exercise actual parent loss.
