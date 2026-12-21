"""Pure freshness checks shared by the ROS snapshot and relay nodes."""
from __future__ import annotations

import math
from typing import Mapping

DEFAULT_THRESHOLDS_SECONDS = {
    "map": 5.0,
    "odometry": 1.0,
    "lidar": 1.0,
}


def evaluate_received_ages(
    received_at: Mapping[str, float | None],
    now_monotonic: float,
    thresholds_seconds: Mapping[str, float] | None = None,
    stamp_ages_sec: Mapping[str, float | None] | None = None,
) -> dict:
    """Classify source age from monotonic receive times; missing data fails closed."""
    thresholds = dict(thresholds_seconds or DEFAULT_THRESHOLDS_SECONDS)
    sources: dict[str, dict] = {}
    for name, limit in thresholds.items():
        received = received_at.get(name)
        if received is None:
            sources[name] = {
                "status": "UNAVAILABLE", "age_sec": None,
                "message_stamp_age_sec": None, "limit_sec": float(limit),
            }
            continue
        try:
            age = float(now_monotonic) - float(received)
            limit_value = float(limit)
        except (TypeError, ValueError):
            sources[name] = {
                "status": "INVALID", "age_sec": None,
                "message_stamp_age_sec": None, "limit_sec": None,
            }
            continue
        stamp_age = None
        stamp_status = "LIVE"
        if stamp_ages_sec is not None:
            stamp_raw = stamp_ages_sec.get(name)
            try:
                stamp_age = float(stamp_raw) if stamp_raw is not None else None
            except (TypeError, ValueError):
                stamp_age = None
            if stamp_age is None or not math.isfinite(stamp_age) or stamp_age < 0:
                stamp_status = "INVALID"
            elif stamp_age > limit_value:
                stamp_status = "STALE"
        if not math.isfinite(age) or not math.isfinite(limit_value) or limit_value <= 0 or age < 0:
            status = "INVALID"
            age_value = None
        else:
            status = "LIVE" if age <= limit_value else "STALE"
            age_value = round(age, 3)
        if status == "LIVE" and stamp_status != "LIVE":
            status = "STALE" if stamp_status == "STALE" else "INVALID"
        sources[name] = {
            "status": status,
            "age_sec": age_value,
            "message_stamp_age_sec": None if stamp_age is None else round(stamp_age, 3),
            "limit_sec": limit_value,
        }

    statuses = [item["status"] for item in sources.values()]
    if statuses and all(status == "LIVE" for status in statuses):
        overall = "LIVE"
    elif "STALE" in statuses:
        overall = "STALE"
    else:
        overall = "UNAVAILABLE"
    return {"status": overall, "sources": sources}


def validate_snapshot_freshness(
    sensor_freshness: object,
    snapshot_age_sec: float,
    max_snapshot_age_sec: float = 3.5,
    required_sources: tuple[str, ...] = ("map", "odometry", "lidar"),
) -> tuple[str, str | None]:
    """Validate both the file heartbeat and each source's independent age."""
    try:
        file_age = float(snapshot_age_sec)
        file_limit = float(max_snapshot_age_sec)
    except (TypeError, ValueError):
        return "UNVERIFIED", "Snapshot age could not be validated."
    if not math.isfinite(file_age) or file_age < 0:
        return "UNVERIFIED", "Snapshot age is invalid."
    if file_age > file_limit:
        return "STALE", f"Snapshot writer is {file_age:.1f}s old."

    if not isinstance(sensor_freshness, dict):
        return "UNVERIFIED", "Per-sensor receive timestamps are missing."
    sources = sensor_freshness.get("sources")
    if not isinstance(sources, dict):
        return "UNVERIFIED", "Per-sensor freshness records are missing."

    for name in required_sources:
        item = sources.get(name)
        if not isinstance(item, dict):
            return "UNVERIFIED", f"Freshness for {name} is missing."
        status = item.get("status")
        if status == "STALE":
            return "STALE", f"{name} data is stale."
        if status != "LIVE":
            return "UNAVAILABLE", f"{name} data is not verified live."
        try:
            received_age = float(item["age_sec"])
            limit = float(item["limit_sec"])
            stamp_age = float(item["message_stamp_age_sec"])
        except (KeyError, TypeError, ValueError):
            return "UNVERIFIED", f"Complete age evidence for {name} is missing."
        if (not all(math.isfinite(value) for value in (received_age, stamp_age, limit))
                or min(received_age, stamp_age) < 0 or limit <= 0):
            return "UNVERIFIED", f"Invalid age evidence for {name}."
        # A cached but recently written file continues aging after capture.
        # Wall-clock elapsed time extends receive age; simulation stamp age
        # is checked at capture because sim time may run slower than wall time.
        if received_age + file_age > limit or stamp_age > limit:
            return "STALE", f"{name} data is stale."
    return "LIVE", None
