"""Legacy waypoint helpers and a fail-closed disabled direct-motion entry point.

All simulation movement uses the Nav2 action path and independent safety relay.
This module contains no direct cmd_vel publisher.
"""
from __future__ import annotations

from datetime import datetime, timezone
import math
from typing import Callable

CONTAINER = "autofleet-desktop"
VEHICLES = {
    "blue": {
        "cmd_topic": "/model/vehicle_blue/cmd_vel",
        "odom_topic": "/model/vehicle_blue/odometry",
    },
}

# Retained as historical experiment metadata only; these are not active motion settings.
MISSION_DISTANCE_M = 0.75
MISSION_SPEED_MPS = 0.05
MISSION_MAX_ANGULAR_RADPS = 0.12
MISSION_MAX_DURATION_S = 32.0
ARRIVAL_TOLERANCE_M = 0.03


def normalize_angle(angle: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def target_from_pose(
    x: float, y: float, yaw: float, distance_m: float = MISSION_DISTANCE_M
) -> dict:
    """Return a forward waypoint relative to a supplied pose; does not move a robot."""
    values = (x, y, yaw, distance_m)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        raise ValueError("Waypoint inputs must be finite numbers.")
    if not 0.1 <= distance_m <= MISSION_DISTANCE_M:
        raise ValueError(f"Mission distance must be between 0.1 and {MISSION_DISTANCE_M} m.")
    return {
        "x_m": x + distance_m * math.cos(yaw),
        "y_m": y + distance_m * math.sin(yaw),
    }


def _result(status: str, explanation: str, **details) -> dict:
    return {
        "status": status,
        "explanation": explanation,
        "simulation_container": CONTAINER,
        "verified_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "safety_scope": (
            "No direct motion command is available in this legacy waypoint module. "
            "Simulation movement must use the Nav2 action path and independent fail-closed relay."
        ),
        **details,
    }


def run_industrial_mission(
    vehicle: str, on_progress: Callable[[str], None] | None = None
) -> dict:
    """Refuse the retired direct-cmd_vel waypoint mission without contacting Docker/ROS."""
    if vehicle not in VEHICLES:
        return _result(
            "REFUSED",
            "This RoboFix simulation is configured for one blue robot only.",
            movement_command_sent=False,
        )

    if on_progress:
        on_progress(
            "Direct velocity waypoint missions are disabled. Use the Nav2 collision-checked simulation workflow."
        )
    return _result(
        "REFUSED_SAFETY_INTERLOCK_REQUIRED",
        "No movement command was sent. The legacy direct-cmd_vel mission has been removed. "
        "Only the Nav2 simulation action path with fresh-sensor and full-footprint safety gates is available.",
        movement_command_sent=False,
    )
