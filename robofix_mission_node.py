#!/usr/bin/env python3
"""Retired direct-cmd_vel controller; use the Nav2 collision-checked path."""
from __future__ import annotations

import json


def main() -> int:
    result = {
        "controller_status": "REFUSED_SAFETY_INTERLOCK_REQUIRED",
        "movement_command_sent": False,
        "explanation": (
            "This legacy direct velocity controller has been disabled. "
            "RoboFix movement must use the Nav2 action path with planner/controller "
            "collision checking and the independent fail-closed velocity relay."
        ),
    }
    print("ROBOFIX_RESULT:" + json.dumps(result, separators=(",", ":")), flush=True)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
