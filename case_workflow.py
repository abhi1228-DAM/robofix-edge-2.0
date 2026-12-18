"""Case classification and read-only robotics diagnostics.

Direct velocity test commands are intentionally disabled. Simulation motion
uses only the Nav2 collision-checked, fail-closed action path.
"""
from __future__ import annotations

import math
import re
from typing import Callable


COMMAND_TOPICS = {
    "blue": "/model/vehicle_blue/cmd_vel",
}


def classify_case(description: str) -> dict:
    """Classify common robotics cases without executing or trusting user text."""
    text = (description or "").strip().lower()
    vehicle = "green" if re.search(r"\b(green|vehicle_green)\b", text) else (
        "blue" if re.search(r"\b(blue|vehicle_blue)\b", text) else None
    )
    if not text:
        return {"kind": "EMPTY", "label": "Describe a robotics case", "vehicle": vehicle}

    no_motion_terms = (
        "not moving", "does not move", "doesn't move", "won't move",
        "wont move", "cannot move", "can't move", "stationary",
        "stuck", "no motion", "not responding", "not driving",
    )
    if any(term in text for term in no_motion_terms):
        return {
            "kind": "NO_MOTION",
            "label": "Robot movement not observed",
            "vehicle": vehicle,
            "action": "READ_ONLY_DIAGNOSTICS_ONLY",
        }

    mission_terms = (
        "transport", "deliver", "delivery", "material transfer",
        "loading station", "drop-off", "drop off", "warehouse",
        "waypoint", "industrial mission", "move to", "navigate to",
        "go to the station", "work order",
    )
    if any(term in text for term in mission_terms):
        return {
            "kind": "INDUSTRIAL_MISSION",
            "label": "Industrial waypoint mission",
            "vehicle": vehicle,
            "action": "NAV2_COLLISION_CHECKED_SIMULATION_ONLY",
        }
    if any(term in text for term in ("camera", "lidar", "laser scan", "object detection", "perception")):
        return {"kind": "PERCEPTION", "label": "Perception / sensor availability", "vehicle": vehicle}
    if any(term in text for term in ("frequency", "message rate", "low rate", "slow odometry", "telemetry", "hz")):
        return {"kind": "TELEMETRY", "label": "Telemetry / publication frequency", "vehicle": vehicle}
    if any(term in text for term in ("missing topic", "topic missing", "missing node", "node missing", "bridge", "ros graph", "resource")):
        return {"kind": "RESOURCE_DISCOVERY", "label": "ROS 2 resource / bridge discovery", "vehicle": vehicle}
    return {"kind": "GENERAL", "label": "General robotics investigation", "vehicle": vehicle}


def displacement_m(before: dict | None, after: dict | None) -> float | None:
    """Return planar displacement between two valid odometry samples."""
    if not before or not after:
        return None
    fields = ("position_x_m", "position_y_m")
    try:
        values = [before[k] for k in fields] + [after[k] for k in fields]
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            return None
        return math.hypot(after[fields[0]] - before[fields[0]], after[fields[1]] - before[fields[1]])
    except (KeyError, TypeError):
        return None


def _step(callback: Callable[[str], None] | None, message: str) -> None:
    if callback:
        callback(message)


def run_safe_motion_test(vehicle: str, on_step: Callable[[str], None] | None = None) -> dict:
    """Refuse the retired direct-Twist test; never publish velocity here."""
    if vehicle not in COMMAND_TOPICS:
        return {
            "status": "REFUSED",
            "vehicle": vehicle,
            "movement_command_sent": False,
            "explanation": "This RoboFix simulation is configured for one blue robot only.",
        }

    _step(
        on_step,
        "Direct velocity tests are disabled. Only the Nav2 collision-checked simulation path is available.",
    )
    return {
        "status": "REFUSED_SAFETY_INTERLOCK_REQUIRED",
        "vehicle": vehicle,
        "command_topic": COMMAND_TOPICS[vehicle],
        "movement_command_sent": False,
        "explanation": (
            "No movement command was sent. The retired direct cmd_vel test has been removed. "
            "Use only the Nav2 simulation action path with planner/controller collision checks, "
            "fresh costmap/odometry/LiDAR gates, a clear full robot footprint and operator stop."
        ),
    }


def explain_vehicle_state(state: dict | None) -> str:
    """Produce a factual plain-language explanation from one odometry sample."""
    if not state or state.get("status") != "LIVE":
        detail = (state or {}).get("error")
        return "No current odometry sample is available; RoboFix cannot infer the robot's motion." + (
            f" Collection detail: {detail}" if detail else ""
        )

    motion = state.get("motion_state", "UNKNOWN")
    vx = state.get("linear_x_mps")
    wz = state.get("angular_z_radps")
    x = state.get("position_x_m")
    y = state.get("position_y_m")
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (vx, wz, x, y)):
        return "The odometry sample is marked LIVE, but required numeric fields are invalid; motion is inconclusive."

    if motion == "STATIONARY":
        interpretation = "Measured forward and angular velocities are both below the display classification threshold; no movement is currently observed."
    elif motion == "TURNING":
        interpretation = "Measured angular velocity indicates the robot is turning with little forward motion."
    elif motion == "MOVING_AND_TURNING":
        interpretation = "Measured forward and angular velocities indicate translation and rotation."
    elif motion == "MOVING":
        interpretation = "Measured forward velocity indicates translation, with little angular motion."
    else:
        interpretation = "The motion state is not recognized; no stronger conclusion is made."

    return (
        f"ROS 2 odometry is live. Local pose: X={x:.3f} m, Y={y:.3f} m. "
        f"Measured Vx={vx:.3f} m/s and ωz={wz:.3f} rad/s. {interpretation}"
    )
