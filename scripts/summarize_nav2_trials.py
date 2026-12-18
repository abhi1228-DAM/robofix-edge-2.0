#!/usr/bin/env python3
"""Summarize verified simulation-only Nav2 goal trials from a RoboFix CSV."""
from __future__ import annotations
import argparse
import csv
import statistics
from pathlib import Path

def as_float(row: dict[str, str], key: str) -> float | None:
    try:
        value = float(row[key])
        return value if value == value and abs(value) != float("inf") else None
    except (KeyError, TypeError, ValueError):
        return None

def summarize(path: Path) -> dict:
    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError("The trial CSV contains no data rows.")
    verified = [
        row for row in rows
        if row.get("goal_completion_verified", "").strip().lower() in ("1", "true", "yes")
    ]
    errors = [v for row in verified if (v := as_float(row, "final_position_error_m")) is not None]
    times = [v for row in verified if (v := as_float(row, "elapsed_wall_s")) is not None]
    action_successes = sum(row.get("action_status") == "SUCCEEDED" for row in rows)
    status_counts: dict[str, int] = {}
    for row in rows:
        status = row.get("action_status", "UNKNOWN")
        status_counts[status] = status_counts.get(status, 0) + 1
    return {
        "attempts": len(rows),
        "nav2_action_successes": action_successes,
        "verified_goal_arrivals": len(verified),
        "verified_success_rate": len(verified) / len(rows),
        "median_verified_position_error_m": statistics.median(errors) if errors else None,
        "median_verified_elapsed_s": statistics.median(times) if times else None,
        "action_status_counts": status_counts,
        "all_verified": len(verified) == len(rows),
    }

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file", type=Path)
    args = parser.parse_args()
    result = summarize(args.csv_file)
    print(f"Trials attempted: {result['attempts']}")
    print(f"Nav2 action successes: {result['nav2_action_successes']}")
    print(f"Verified goal arrivals: {result['verified_goal_arrivals']}")
    print(f"Verified success rate: {result['verified_success_rate']:.1%}")
    print(f"Median position error (verified): {result['median_verified_position_error_m']}")
    print(f"Median elapsed time (verified): {result['median_verified_elapsed_s']}")
    print(f"Action status counts: {result['action_status_counts']}")
    if not result["all_verified"]:
        print("Some trials were not verified. Do not report them as completed arrivals.")
        return 1
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
