import math
import pytest

from industrial_mission import (
    MISSION_DISTANCE_M,
    MISSION_SPEED_MPS,
    normalize_angle,
    target_from_pose,
    run_industrial_mission,
)


def test_target_is_forward_from_current_pose():
    target = target_from_pose(0.0, 0.0, 0.0)
    assert target["x_m"] == pytest.approx(0.75)
    assert target["y_m"] == pytest.approx(0.0)


def test_target_respects_current_heading():
    target = target_from_pose(1.0, 2.0, math.pi / 2)
    assert target["x_m"] == pytest.approx(1.0)
    assert target["y_m"] == pytest.approx(2.75)


def test_target_distance_is_bounded():
    with pytest.raises(ValueError):
        target_from_pose(0, 0, 0, 1.0)
    with pytest.raises(ValueError):
        target_from_pose(0, 0, 0, 0.05)


def test_target_rejects_non_finite_values():
    with pytest.raises(ValueError):
        target_from_pose(float("nan"), 0, 0)


def test_angle_normalization():
    assert normalize_angle(3 * math.pi) == pytest.approx(math.pi)
    assert normalize_angle(-3 * math.pi) == pytest.approx(-math.pi)


def test_mission_is_configured_for_one_blue_robot():
    from industrial_mission import VEHICLES
    assert tuple(VEHICLES) == ("blue",)
    assert VEHICLES["blue"]["cmd_topic"] == "/model/vehicle_blue/cmd_vel"


def test_mission_limits_are_intentionally_bounded():
    assert MISSION_DISTANCE_M == 0.75
    assert MISSION_SPEED_MPS == 0.05


def test_waypoint_arrival_tolerance_is_tightened():
    from industrial_mission import ARRIVAL_TOLERANCE_M
    assert ARRIVAL_TOLERANCE_M == 0.03



def test_direct_velocity_waypoint_mission_is_removed_and_refused():
    result = run_industrial_mission("blue")
    assert result["status"] == "REFUSED_SAFETY_INTERLOCK_REQUIRED"
    assert result["movement_command_sent"] is False
    assert "legacy direct-cmd_vel mission has been removed" in result["explanation"]
