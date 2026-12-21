#!/usr/bin/env python3
"""Maintain one low-overhead live SLAM/odom/LiDAR/TF snapshot for the UI.

Runs inside the RoboFix SLAM sidecar and writes an atomic JSON snapshot to the
existing /maps bind mount. Streamlit reads that local file directly, avoiding
a new docker/ROS CLI process during every UI fragment refresh.
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import rclpy

from live_map_snapshot import Snapshot


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        default="/maps/.robofix_live_snapshot.json",
        help="Atomic JSON snapshot path on the /maps bind mount.",
    )
    parser.add_argument("--publish-hz", type=float, default=2.0)
    args = parser.parse_args()
    if args.publish_hz <= 0 or args.publish_hz > 10:
        parser.error("--publish-hz must be greater than 0 and at most 10")

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_name(output.name + ".tmp")
    period = 1.0 / args.publish_hz

    rclpy.init()
    node = Snapshot()
    last_write = 0.0
    last_log = 0.0
    try:
        node.get_logger().info(
            f"Persistent dashboard snapshot monitor writing {output} at {args.publish_hz:.1f} Hz"
        )
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_write < period:
                continue
            if not (node.map_msg and node.odom_msg and node.scan_msg):
                continue

            data = node.build()
            # The browser can distinguish a partial map from a stale stream.
            data["captured_unix"] = time.time()
            data["snapshot_sequence_monotonic"] = now
            encoded = json.dumps(data, separators=(",", ":"), allow_nan=False)
            temporary.write_text(encoded, encoding="utf-8")
            os.replace(temporary, output)
            last_write = now

            if now - last_log >= 30.0:
                map_data = data.get("map") or {}
                scan_data = data.get("scan") or {}
                node.get_logger().info(
                    f"Dashboard snapshot {data.get('status', 'UNKNOWN')}: "
                    f"map={map_data.get('source_width')}x{map_data.get('source_height')}, "
                    f"LiDAR={scan_data.get('valid_count')}/{scan_data.get('sample_count')}, "
                    f"robot_tf={bool(data.get('tf', {}).get('map_to_drive_axle'))}"
                )
                last_log = now
    except KeyboardInterrupt:
        pass
    finally:
        temporary.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
