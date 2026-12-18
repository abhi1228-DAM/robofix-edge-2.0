"""Start, stop and inspect the simulation-only Nav2 obstacle course."""
from __future__ import annotations
import subprocess
import math
import re

CONTAINER = "robofix-nav2"
LOG = "/tmp/robofix_frontier_explorer.log"


def _run(command: list[str], timeout: int = 12):
    return subprocess.run(command, capture_output=True, text=True, timeout=timeout, check=False)


def start_obstacle_course() -> dict:
    # Require fresh TF and a stationary, collision-free footprint before exploration.
    preflight = _run([
        "docker", "exec", CONTAINER, "bash", "-lc",
        "source /opt/ros/humble/setup.bash && python3 /config/verify_tf_chain.py && python3 /config/preflight_nav2.py",
    ], timeout=20)
    if preflight.returncode != 0:
        detail = (preflight.stdout + "\n" + preflight.stderr).strip()
        return {"status": "BLOCKED", "detail": detail[-1800:]}

    running = _run([
        "docker", "exec", CONTAINER, "bash", "-lc",
        "pgrep -f '[f]rontier_explorer.py' >/dev/null",
    ], timeout=5)
    if running.returncode == 0:
        return {"status": "ALREADY_RUNNING", "detail": "A frontier exploration process is already active."}

    reset_stop = _run([
        "docker", "exec", CONTAINER, "bash", "-lc",
        "source /opt/ros/humble/setup.bash && ros2 topic pub --once /robofix/patrol/stop std_msgs/msg/Bool '{data: false}'",
    ], timeout=8)
    if reset_stop.returncode != 0:
        detail = (reset_stop.stdout + "\n" + reset_stop.stderr).strip()
        return {"status": "BLOCKED", "detail": "Could not clear the operator stop latch: " + detail[-1200:]}

    launch = _run([
        "docker", "exec", "-d", CONTAINER, "bash", "-lc",
        f"source /opt/ros/humble/setup.bash && nohup python3 /config/frontier_explorer.py >{LOG} 2>&1 </dev/null &",
    ])
    if launch.returncode != 0:
        return {"status": "FAILED", "detail": (launch.stderr or launch.stdout)[-1000:]}
    return {"status": "STARTED", "detail": "Autonomous frontier explorer started after live TF and footprint preflight."}


def stop_obstacle_course() -> dict:
    result = _run([
        "docker", "exec", CONTAINER, "bash", "-lc",
        "source /opt/ros/humble/setup.bash && ros2 topic pub --once /robofix/patrol/stop std_msgs/msg/Bool '{data: true}'",
    ], timeout=8)
    return {"status": "STOP_REQUESTED" if result.returncode == 0 else "STOP_FAILED",
            "detail": (result.stdout + result.stderr)[-1000:]}


def read_obstacle_course_log() -> str:
    result = _run(["docker", "exec", CONTAINER, "bash", "-lc", f"cat {LOG} 2>/dev/null || true"], timeout=5)
    return result.stdout[-5000:]
