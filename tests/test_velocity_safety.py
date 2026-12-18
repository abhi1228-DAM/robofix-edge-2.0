"""Bounded Nav2 relay velocity policy tests."""
import math

from deployment.physical_ai.scripts.velocity_safety import (
    allow_motion_command, clamp_nav2_command,
)


def test_allows_only_small_reverse_trim_needed_by_nav2():
    assert clamp_nav2_command(-0.012, 0.0) == (-0.012, 0.0)
    assert clamp_nav2_command(-0.2, 0.0) == (-0.02, 0.0)


def test_caps_forward_and_turning_speeds():
    assert clamp_nav2_command(0.5, 0.8) == (0.12, 0.25)
    assert clamp_nav2_command(-0.5, -0.8) == (-0.02, -0.25)


def test_non_finite_commands_are_replaced_by_zero():
    assert clamp_nav2_command(math.nan, math.inf) == (0.0, 0.0)


def _fresh_safety_evidence():
    return {
        "status": "LIVE",
        "sources": {
            "costmap": {"status": "LIVE", "age_sec": 0.1},
            "odometry": {"status": "LIVE", "age_sec": 0.02},
            "lidar": {"status": "LIVE", "age_sec": 0.05},
        },
    }


def test_motion_requires_all_sensor_sources_and_clear_footprint():
    allowed, reason = allow_motion_command(_fresh_safety_evidence(), True)
    assert allowed is True
    assert "fresh" in reason


def test_motion_is_blocked_when_any_sensor_is_stale():
    evidence = _fresh_safety_evidence()
    evidence["sources"]["lidar"]["status"] = "STALE"
    allowed, reason = allow_motion_command(evidence, True)
    assert allowed is False
    assert "lidar" in reason


def test_motion_is_blocked_when_footprint_is_not_clear():
    allowed, reason = allow_motion_command(_fresh_safety_evidence(), False)
    assert allowed is False
    assert "footprint" in reason


def test_operator_stop_overrides_otherwise_valid_safety_evidence():
    allowed, reason = allow_motion_command(
        _fresh_safety_evidence(), True, operator_stop_active=True
    )
    assert allowed is False
    assert "operator stop" in reason
