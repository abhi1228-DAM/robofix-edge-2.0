from case_workflow import (
    classify_case, displacement_m, explain_vehicle_state, run_safe_motion_test,
)


def test_blue_no_motion_case():
    result = classify_case("Blue robot is not moving")
    assert result["kind"] == "NO_MOTION"
    assert result["vehicle"] == "blue"


def test_green_case_is_identified_but_not_a_configured_robot():
    result = classify_case("The green vehicle is stuck")
    assert result["kind"] == "NO_MOTION"
    assert result["vehicle"] == "green"


def test_resource_case():
    assert classify_case("ROS bridge missing topic") ["kind"] == "RESOURCE_DISCOVERY"


def test_telemetry_case():
    assert classify_case("Green odometry frequency is low") ["kind"] == "TELEMETRY"


def test_perception_case():
    assert classify_case("Camera and LiDAR object detection unavailable") ["kind"] == "PERCEPTION"


def test_general_case_does_not_authorize_motion():
    result = classify_case("Explain why the robot has a delay")
    assert result["kind"] == "GENERAL"
    assert "action" not in result


def test_displacement_calculation():
    before = {"position_x_m": 1.0, "position_y_m": 2.0}
    after = {"position_x_m": 1.03, "position_y_m": 2.04}
    assert abs(displacement_m(before, after) - 0.05) < 1e-9


def test_displacement_requires_numeric_samples():
    assert displacement_m({"position_x_m": 0}, {"position_x_m": 1}) is None


def test_explanation_uses_measured_stationary_state():
    state = {
        "status": "LIVE", "motion_state": "STATIONARY",
        "position_x_m": 0.0, "position_y_m": 0.0,
        "linear_x_mps": 0.0, "angular_z_radps": 0.0,
    }
    explanation = explain_vehicle_state(state)
    assert "odometry is live" in explanation
    assert "no movement is currently observed" in explanation



def test_direct_raw_velocity_test_is_disabled():
    result = run_safe_motion_test("blue")
    assert result["status"] == "REFUSED_SAFETY_INTERLOCK_REQUIRED"
    assert result["movement_command_sent"] is False
    assert "retired direct cmd_vel test has been removed" in result["explanation"]
