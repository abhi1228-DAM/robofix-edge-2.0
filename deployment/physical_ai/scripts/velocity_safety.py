"""Fail-closed safety policy for the Nav2-to-Gazebo velocity relay."""
from __future__ import annotations

import math

MIN_LINEAR_X_MPS = -0.02
MAX_LINEAR_X_MPS = 0.12
MAX_ANGULAR_Z_RADPS = 0.25
REQUIRED_LIVE_SOURCES = ("costmap", "odometry", "lidar")


def clamp_nav2_command(linear_x: float, angular_z: float) -> tuple[float, float]:
    """Bound planar Nav2 commands and replace non-finite values with zero."""
    linear = float(linear_x)
    angular = float(angular_z)
    if not math.isfinite(linear):
        linear = 0.0
    if not math.isfinite(angular):
        angular = 0.0
    return (
        max(MIN_LINEAR_X_MPS, min(MAX_LINEAR_X_MPS, linear)),
        max(-MAX_ANGULAR_Z_RADPS, min(MAX_ANGULAR_Z_RADPS, angular)),
    )


def allow_motion_command(
    freshness: dict,
    footprint_is_clear: bool,
    operator_stop_active: bool = False,
) -> tuple[bool, str]:
    """Permit non-zero motion only with fresh independent evidence and a clear footprint."""
    if operator_stop_active:
        return False, "operator stop is active"
    if not isinstance(freshness, dict):
        return False, "sensor freshness evidence is unavailable"
    sources = freshness.get("sources")
    if not isinstance(sources, dict):
        return False, "sensor freshness records are unavailable"
    for source in REQUIRED_LIVE_SOURCES:
        item = sources.get(source)
        if not isinstance(item, dict) or item.get("status") != "LIVE":
            return False, f"{source} data is not verified live"
    if not footprint_is_clear:
        return False, "robot footprint is not verified clear"
    return True, "fresh costmap, odometry and LiDAR; current footprint clear"
