import json
import os
import time

import live_mapping


def test_live_mapping_reads_recent_atomic_snapshot(monkeypatch, tmp_path):
    path = tmp_path / "snapshot.json"
    payload = {
        "status": "LIVE",
        "sensor_freshness": {"status": "LIVE", "sources": {
            "map": {"status": "LIVE", "age_sec": 0.2, "message_stamp_age_sec": 0.2, "limit_sec": 5.0},
            "odometry": {"status": "LIVE", "age_sec": 0.03, "message_stamp_age_sec": 0.03, "limit_sec": 1.0},
            "lidar": {"status": "LIVE", "age_sec": 0.05, "message_stamp_age_sec": 0.05, "limit_sec": 1.0},
        }},
        "map": {"source_width": 12, "source_height": 10},
        "odom": {"x": 1.2, "y": -0.4},
        "scan": {"valid_count": 333, "sample_count": 360},
        "tf": {"map_to_drive_axle": True},
    }
    path.write_text(json.dumps(payload), encoding="utf-8")
    monkeypatch.setattr(live_mapping, "SNAPSHOT_PATH", path)

    result = live_mapping.collect_live_mapping()

    assert result["status"] == "LIVE"
    assert result["map"]["source_width"] == 12
    assert result["odom"]["x"] == 1.2
    assert result["scan"]["valid_count"] == 333
    assert result["snapshot_age_sec"] < 3.5


def test_live_mapping_marks_old_snapshot_stale(monkeypatch, tmp_path):
    path = tmp_path / "snapshot.json"
    payload = {
        "status": "LIVE",
        "map": {"source_width": 12, "source_height": 10},
        "odom": {"x": 1.2, "y": -0.4},
    }
    path.write_text(json.dumps(payload), encoding="utf-8")
    old = time.time() - live_mapping.MAX_SNAPSHOT_AGE_SEC - 2
    os.utime(path, (old, old))
    monkeypatch.setattr(live_mapping, "SNAPSHOT_PATH", path)

    result = live_mapping.collect_live_mapping()

    assert result["status"] == "STALE"
    assert result["map"]["source_width"] == 12
    assert "old" in result["error"]


def test_live_mapping_uses_startup_fallback_if_monitor_file_missing(monkeypatch, tmp_path):
    monkeypatch.setattr(live_mapping, "SNAPSHOT_PATH", tmp_path / "missing.json")
    monkeypatch.setattr(
        live_mapping,
        "_read_direct_snapshot",
        lambda: {"status": "LIVE", "sensor_freshness": {"status": "LIVE", "sources": {
                "map": {"status": "LIVE", "age_sec": 0.2, "message_stamp_age_sec": 0.2, "limit_sec": 5.0}, "odometry": {"status": "LIVE", "age_sec": 0.03, "message_stamp_age_sec": 0.03, "limit_sec": 1.0},
                "lidar": {"status": "LIVE", "age_sec": 0.05, "message_stamp_age_sec": 0.05, "limit_sec": 1.0}},}, "map": {"source_width": 20}},
    )

    result = live_mapping.collect_live_mapping()

    assert result["status"] == "LIVE"
    assert result["map"]["source_width"] == 20


def test_live_mapping_marks_stale_sensor_even_when_snapshot_file_is_recent(monkeypatch, tmp_path):
    path = tmp_path / "snapshot.json"
    payload = {
        "status": "LIVE",
        "sensor_freshness": {
            "status": "STALE",
            "sources": {
                "map": {"status": "LIVE", "age_sec": 0.2, "message_stamp_age_sec": 0.2, "limit_sec": 5.0},
                "odometry": {"status": "LIVE", "age_sec": 0.03, "message_stamp_age_sec": 0.03, "limit_sec": 1.0},
                "lidar": {"status": "STALE", "age_sec": 4.2},
            },
        },
        "map": {"source_width": 12, "source_height": 10},
        "odom": {"x": 1.2, "y": -0.4},
        "scan": {"valid_count": 333, "sample_count": 360},
    }
    path.write_text(json.dumps(payload), encoding="utf-8")
    monkeypatch.setattr(live_mapping, "SNAPSHOT_PATH", path)

    result = live_mapping.collect_live_mapping()

    assert result["snapshot_age_sec"] < 3.5
    assert result["status"] == "STALE"
    assert "lidar" in result["error"]


def test_live_mapping_marks_legacy_snapshot_unverified(monkeypatch, tmp_path):
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps({"status": "LIVE", "map": {"source_width": 4}}), encoding="utf-8")
    monkeypatch.setattr(live_mapping, "SNAPSHOT_PATH", path)

    result = live_mapping.collect_live_mapping()

    assert result["status"] == "UNVERIFIED"
    assert "timestamps" in result["error"]
