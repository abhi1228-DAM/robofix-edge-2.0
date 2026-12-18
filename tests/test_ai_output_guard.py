from ai_output_guard import (
    guard_log_explanation,
    guard_resource_explanation,
    guard_telemetry_explanation,
)


def test_low_telemetry_explanation_that_claims_within_tolerance_is_replaced():
    text, result = guard_telemetry_explanation(
        "Status LOW. The scan frequency is within the configured deviation tolerance.",
        {
            "/model/vehicle_blue/scan": {
                "status": "LOW",
                "within_tolerance": False,
                "topic": "/model/vehicle_blue/scan",
                "observed_rate_hz": 5.0,
                "configured_rate_hz": 10.0,
                "expected_rate_hz": 10.0,
                "real_time_factor": 1.0,
                "deviation_percent": -50.0,
                "tolerance_percent": 20.0,
                "message": "Observed message frequency is below expectation.",
            }
        },
    )
    assert result["accepted"] is False
    assert result["fallback"] == "deterministic_telemetry_assessment"
    assert "Status:** LOW" in text


def test_high_telemetry_json_with_inconclusive_overall_status_is_replaced():
    text, result = guard_telemetry_explanation(
        '{"Overall Assessment":{"Status":"INCONCLUSIVE"},'
        '"Details":{"Status":"HIGH","Within configured tolerance":false}}',
        {
            "/model/vehicle_blue/odometry": {
                "status": "HIGH",
                "within_tolerance": False,
                "topic": "/model/vehicle_blue/odometry",
                "observed_rate_hz": 25.0,
                "configured_rate_hz": 20.0,
                "expected_rate_hz": 20.0,
                "real_time_factor": 1.0,
                "deviation_percent": 25.0,
                "tolerance_percent": 20.0,
                "message": "Observed message frequency is above expectation.",
            }
        },
    )
    assert result["accepted"] is False
    assert "Status:** HIGH" in text


def test_normal_telemetry_explanation_is_allowed():
    text, result = guard_telemetry_explanation(
        "Status NORMAL. The observed frequency is within configured tolerance.",
        {
            "/model/vehicle_blue/odometry": {
                "status": "NORMAL",
                "within_tolerance": True,
                "topic": "/model/vehicle_blue/odometry",
                "observed_rate_hz": 19.5,
                "configured_rate_hz": 20.0,
                "expected_rate_hz": 19.8,
                "real_time_factor": 0.99,
                "deviation_percent": -1.52,
                "tolerance_percent": 20.0,
                "message": "Observed message frequency is within tolerance.",
            }
        },
    )
    assert result["accepted"] is True
    assert "Status NORMAL" in text


def test_resource_guard_adds_exact_deterministic_clean_result():
    text, result = guard_resource_explanation(
        "The graph contained all expected nodes and topics.",
        "SUCCESS_NO_CONFIGURED_FAULTS",
        [],
    )
    assert result["accepted"] is False
    assert "No configured missing-resource faults were detected." in text


def test_log_guard_replaces_unsupported_sensor_speculation():
    logs = "[ERROR] [controller_server]: Failed to compute path: planner returned no valid path."
    text, result = guard_log_explanation(
        "The planner failed. The sensors may be obstructed or malfunctioning.",
        logs,
    )
    assert result["accepted"] is False
    assert "Evidence-only log assessment" in text
    assert "No additional subsystem cause is inferred." in text


def test_log_guard_allows_evidence_only_log_explanation():
    logs = "[ERROR] [controller_server]: Failed to compute path: planner returned no valid path."
    text, result = guard_log_explanation(
        "The supplied log reports a planner error. The root cause cannot be determined.",
        logs,
    )
    assert result["accepted"] is True
    assert "planner error" in text


def test_high_topic_with_normal_overall_summary_is_replaced():
    text, result = guard_telemetry_explanation(
        '{"Overall Assessment":{"Status":"NORMAL"},'
        '"Confirmed Telemetry Observations":{"/odom":{"Status":"HIGH",'
        '"Within configured tolerance":false}}',
        {"/odom": {
            "status": "HIGH", "within_tolerance": False, "topic": "/odom",
            "observed_rate_hz": 25.0, "configured_rate_hz": 20.0,
            "expected_rate_hz": 20.0, "real_time_factor": 1.0,
            "deviation_percent": 25.0, "tolerance_percent": 20.0,
            "message": "Observed message frequency is above expectation.",
        }},
    )
    assert result["accepted"] is False
    assert "Status:** HIGH" in text
