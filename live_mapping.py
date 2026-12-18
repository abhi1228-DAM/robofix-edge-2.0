"""Read one atomic, current SLAM/odometry/LiDAR/TF snapshot for RoboFix UI."""
from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

from deployment.physical_ai.scripts.sensor_freshness import validate_snapshot_freshness

CONTAINER = "robofix-slam"
SNAPSHOT_PATH = Path(__file__).resolve().parent / "data" / "maps" / ".robofix_live_snapshot.json"
MAX_SNAPSHOT_AGE_SEC = 3.5


def _read_snapshot_file() -> dict | None:
    try:
        stat = SNAPSHOT_PATH.stat()
        age = max(0.0, time.time() - stat.st_mtime)
        data = json.loads(SNAPSHOT_PATH.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            return None
        data["snapshot_age_sec"] = round(age, 3)
        status, reason = validate_snapshot_freshness(
            data.get("sensor_freshness"), age, MAX_SNAPSHOT_AGE_SEC
        )
        data["status"] = status
        if reason:
            data["error"] = reason
        elif data.get("map") is None:
            data["status"] = "WAITING_FOR_SLAM_MAP"
        return data
    except (OSError, json.JSONDecodeError, ValueError):
        return None


def _read_direct_snapshot() -> dict:
    """Startup fallback used only before the persistent monitor has produced a file."""
    command = [
        "docker", "exec", CONTAINER, "bash", "-lc",
        "source /opt/ros/humble/setup.bash && timeout 4s python3 /config/live_map_snapshot.py",
    ]
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, timeout=5.5, check=False
        )
        if result.returncode != 0:
            detail = (result.stderr or result.stdout or f"exit code {result.returncode}").strip()
            return {"status": "UNAVAILABLE", "error": detail[-500:]}
        lines = [
            line.strip() for line in result.stdout.splitlines()
            if line.strip().startswith("{")
        ]
        if not lines:
            return {"status": "INVALID", "error": "The ROS snapshot process returned no JSON data."}
        data = json.loads(lines[-1])
        status, reason = validate_snapshot_freshness(
            data.get("sensor_freshness"), 0.0, MAX_SNAPSHOT_AGE_SEC
        )
        data["snapshot_age_sec"] = 0.0
        data["status"] = status
        if reason:
            data["error"] = reason
        elif not data.get("map"):
            data["status"] = "WAITING_FOR_SLAM_MAP"
        return data
    except (subprocess.TimeoutExpired, FileNotFoundError, OSError, json.JSONDecodeError) as exc:
        return {"status": "UNAVAILABLE", "error": f"{type(exc).__name__}: {exc}"}


def collect_live_mapping() -> dict:
    """Return the latest snapshot without launching ROS processes on each rerun."""
    snapshot = _read_snapshot_file()
    if snapshot is not None:
        return snapshot
    return _read_direct_snapshot()
