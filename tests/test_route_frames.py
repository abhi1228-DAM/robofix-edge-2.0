"""Regression tests for dynamic map/odom waypoint conversion."""
import math

import pytest

from deployment.physical_ai.scripts.route_frames import (
    transform_is_fresh,
    transform_planar_point,
)


def test_odom_point_is_transformed_using_latest_map_to_odom_translation():
    x, y = transform_planar_point(
        2.0, 1.0,
        translation_x=0.5,
        translation_y=-0.25,
        yaw_rad=0.0,
    )
    assert x == pytest.approx(2.5)
    assert y == pytest.approx(0.75)


def test_odom_point_respects_map_to_odom_rotation():
    x, y = transform_planar_point(
        1.0, 0.0,
        translation_x=0.0,
        translation_y=0.0,
        yaw_rad=math.pi / 2.0,
    )
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(1.0)


def test_non_finite_point_or_transform_is_rejected():
    with pytest.raises(ValueError, match="finite"):
        transform_planar_point(
            math.nan, 0.0,
            translation_x=0.0,
            translation_y=0.0,
            yaw_rad=0.0,
        )


def test_recent_transform_is_fresh():
    assert transform_is_fresh(0.25, max_age_seconds=1.0)


def test_stale_transform_is_rejected():
    assert not transform_is_fresh(1.01, max_age_seconds=1.0)


def test_measured_slam_transform_future_offset_is_accepted():
    assert transform_is_fresh(-0.48, max_age_seconds=1.0)


def test_future_dated_transform_beyond_calibrated_tolerance_is_rejected():
    assert not transform_is_fresh(-0.61, max_age_seconds=1.0)


def test_small_clock_rounding_offset_is_tolerated():
    assert transform_is_fresh(-0.02, max_age_seconds=1.0)


def test_invalid_freshness_values_are_rejected():
    assert not transform_is_fresh(math.inf)
    assert not transform_is_fresh(0.1, max_age_seconds=0.0)
