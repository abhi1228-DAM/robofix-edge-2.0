from deployment.physical_ai.scripts.sensor_freshness import (
    evaluate_received_ages,
    validate_snapshot_freshness,
)


def test_all_fresh_sources_are_live():
    result = evaluate_received_ages(
        {"map": 19.0, "odometry": 19.5, "lidar": 19.7},
        now_monotonic=20.0,
    )
    assert result["status"] == "LIVE"
    assert all(item["status"] == "LIVE" for item in result["sources"].values())


def test_stale_lidar_marks_overall_snapshot_stale():
    result = evaluate_received_ages(
        {"map": 19.0, "odometry": 19.5, "lidar": 17.0},
        now_monotonic=20.0,
    )
    assert result["status"] == "STALE"
    assert result["sources"]["lidar"]["status"] == "STALE"


def test_missing_source_fails_closed_as_unavailable():
    result = evaluate_received_ages(
        {"map": 19.0, "odometry": None, "lidar": 19.8},
        now_monotonic=20.0,
    )
    assert result["status"] == "UNAVAILABLE"
    assert result["sources"]["odometry"]["status"] == "UNAVAILABLE"


def test_future_monotonic_timestamp_is_invalid():
    result = evaluate_received_ages(
        {"map": 21.0, "odometry": 19.5, "lidar": 19.8},
        now_monotonic=20.0,
    )
    assert result["status"] == "UNAVAILABLE"
    assert result["sources"]["map"]["status"] == "INVALID"


def test_snapshot_requires_per_sensor_freshness_records():
    status, reason = validate_snapshot_freshness(None, snapshot_age_sec=0.1)
    assert status == "UNVERIFIED"
    assert "receive timestamps" in reason


def test_old_snapshot_file_is_stale_even_if_sensor_records_are_fresh():
    freshness = {
        "sources": {
            "map": {"status": "LIVE", "age_sec": 0.1, "message_stamp_age_sec": 0.1, "limit_sec": 1.0},
            "odometry": {"status": "LIVE", "age_sec": 0.1, "message_stamp_age_sec": 0.1, "limit_sec": 1.0},
            "lidar": {"status": "LIVE", "age_sec": 0.1, "message_stamp_age_sec": 0.1, "limit_sec": 1.0},
        }
    }
    status, reason = validate_snapshot_freshness(freshness, snapshot_age_sec=5.0)
    assert status == "STALE"
    assert "writer" in reason


def test_fresh_file_does_not_override_stale_sensor():
    freshness = {
        "sources": {
            "map": {"status": "LIVE", "age_sec": 0.1, "message_stamp_age_sec": 0.1, "limit_sec": 1.0},
            "odometry": {"status": "LIVE", "age_sec": 0.1, "message_stamp_age_sec": 0.1, "limit_sec": 1.0},
            "lidar": {"status": "STALE"},
        }
    }
    status, reason = validate_snapshot_freshness(freshness, snapshot_age_sec=0.1)
    assert status == "STALE"
    assert "lidar" in reason


def test_fresh_delivery_of_old_ros_message_stamp_is_stale():
    result = evaluate_received_ages(
        {"map": 19.9, "odometry": 19.9, "lidar": 19.9},
        now_monotonic=20.0,
        stamp_ages_sec={"map": 0.1, "odometry": 0.1, "lidar": 4.0},
    )
    assert result["status"] == "STALE"
    assert result["sources"]["lidar"]["age_sec"] == 0.1
    assert result["sources"]["lidar"]["message_stamp_age_sec"] == 4.0
    assert result["sources"]["lidar"]["status"] == "STALE"


def test_file_age_is_added_to_sensor_receive_age():
    freshness = evaluate_received_ages(
        {"map": 19.0, "odometry": 19.5, "lidar": 19.7},
        now_monotonic=20.0,
        stamp_ages_sec={"map": 1.0, "odometry": 0.5, "lidar": 0.3},
    )
    status, reason = validate_snapshot_freshness(freshness, snapshot_age_sec=0.8)
    assert status == "STALE"
    assert "odometry" in reason


def test_live_status_without_numeric_age_is_unverified():
    freshness = {"sources": {name: {"status": "LIVE"} for name in ("map", "odometry", "lidar")}}
    assert validate_snapshot_freshness(freshness, 0.1)[0] == "UNVERIFIED"
