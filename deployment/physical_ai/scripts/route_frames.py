"""Pure planar frame-conversion and transform-freshness helpers for Nav2 routes."""
from __future__ import annotations

import math


def transform_planar_point(
    x: float,
    y: float,
    translation_x: float,
    translation_y: float,
    yaw_rad: float,
) -> tuple[float, float]:
    """Convert a point from odom coordinates into map coordinates."""
    values = (x, y, translation_x, translation_y, yaw_rad)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("Point and transform values must be finite.")
    cosine = math.cos(float(yaw_rad))
    sine = math.sin(float(yaw_rad))
    return (
        float(translation_x) + cosine * float(x) - sine * float(y),
        float(translation_y) + sine * float(x) + cosine * float(y),
    )


def transform_is_fresh(
    age_seconds: float,
    *,
    max_age_seconds: float = 1.0,
    future_tolerance_seconds: float = 0.60,
) -> bool:
    """Accept recent transforms; reject stale, future-dated or invalid samples.

    SLAM Toolbox in this Gazebo/ROS 2 setup publishes map->odom stamps about
    0.36-0.48 s ahead of /clock, while odometry and LiDAR remain within 0.12 s
    of /clock. The calibrated 0.60 s future tolerance accommodates that measured
    offset; the independent 1.0 s maximum age still rejects stale transforms.
    """
    age = float(age_seconds)
    maximum = float(max_age_seconds)
    future_tolerance = float(future_tolerance_seconds)
    if not all(math.isfinite(v) for v in (age, maximum, future_tolerance)):
        return False
    if maximum <= 0.0 or future_tolerance < 0.0:
        return False
    return -future_tolerance <= age <= maximum
