#!/usr/bin/env python3
"""Read-only preflight aligned with the guarded velocity relay's safety gates."""
from __future__ import annotations

import math
import time

import rclpy
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# Keep these values aligned with GuardedVelocityRelay.
MAX_SOURCE_AGE_SECONDS = {"costmap": 1.5, "odometry": 1.0, "lidar": 1.0}
RELAY_FOOTPRINT_COST_THRESHOLD = 90
PHYSICAL_FOOTPRINT = (-1.711, 0.300, 0.685)


class Preflight(Node):
    def __init__(self):
        super().__init__(
            "robofix_nav2_preflight",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.odom = None
        self.scan = None
        self.costmap = None
        self.received_at = {"odometry": None, "lidar": None, "costmap": None}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/model/vehicle_blue/odometry", self._on_odom, qos)
        self.create_subscription(LaserScan, "/model/vehicle_blue/scan_filtered", self._on_scan, qos)
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_costmap, qos)

    def _on_odom(self, message):
        self.odom = message
        self.received_at["odometry"] = time.monotonic()

    def _on_scan(self, message):
        self.scan = message
        self.received_at["lidar"] = time.monotonic()

    def _on_costmap(self, message):
        self.costmap = message
        self.received_at["costmap"] = time.monotonic()


def _stamp_seconds(message) -> float:
    return float(message.header.stamp.sec) + float(message.header.stamp.nanosec) / 1e9


def main():
    rclpy.init()
    node = Preflight()
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and any(
            value is None for value in (node.odom, node.scan, node.costmap)
        ):
            rclpy.spin_once(node, timeout_sec=0.1)
        if any(value is None for value in (node.odom, node.scan, node.costmap)):
            missing = [
                name for name, value in (
                    ("odometry", node.odom), ("LiDAR", node.scan), ("local costmap", node.costmap)
                ) if value is None
            ]
            print("FAIL: missing " + ", ".join(missing))
            return 1

        transform = None
        tf_deadline = time.monotonic() + 5.0
        last_tf_error = "transform not yet available"
        while time.monotonic() < tf_deadline and transform is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            try:
                transform = node.tf.lookup_transform(
                    node.costmap.header.frame_id, "vehicle_blue/drive_axle", Time()
                )
            except Exception as exc:
                last_tf_error = str(exc)
        if transform is None:
            print(f"FAIL: cannot locate robot in local costmap frame: {last_tf_error}")
            return 1

        now_ros = node.get_clock().now().nanoseconds / 1e9
        now_monotonic = time.monotonic()
        freshness_ok = True
        for name, message in (
            ("costmap", node.costmap), ("odometry", node.odom), ("lidar", node.scan)
        ):
            receive_time = node.received_at[name]
            receive_age = now_monotonic - receive_time if receive_time is not None else math.inf
            stamp_age = now_ros - _stamp_seconds(message)
            limit = MAX_SOURCE_AGE_SECONDS[name]
            valid = (
                now_ros > 0
                and math.isfinite(receive_age) and 0 <= receive_age <= limit
                and math.isfinite(stamp_age) and 0 <= stamp_age <= limit
            )
            freshness_ok = freshness_ok and valid
            state = "LIVE" if valid else "STALE/INVALID"
            print(
                f"freshness_{name}: {state}, receive_age={receive_age:.3f}s, "
                f"message_stamp_age={stamp_age:.3f}s, limit={limit:.3f}s"
            )

        point = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        speed = math.hypot(node.odom.twist.twist.linear.x, node.odom.twist.twist.linear.y)
        omega = abs(node.odom.twist.twist.angular.z)

        scan = node.scan
        front = [
            value for index, value in enumerate(scan.ranges)
            if abs(scan.angle_min + index * scan.angle_increment) <= 0.45
            and math.isfinite(value) and scan.range_min <= value <= scan.range_max
        ]
        front_min = min(front) if front else float("inf")

        grid = node.costmap
        resolution = grid.info.resolution
        if (
            grid.info.width <= 0 or grid.info.height <= 0 or resolution <= 0
            or len(grid.data) != grid.info.width * grid.info.height
        ):
            print("FAIL: local costmap geometry or data length is invalid")
            return 1
        origin_x = grid.info.origin.position.x
        origin_y = grid.info.origin.position.y
        x_min, x_max, half_width = PHYSICAL_FOOTPRINT
        high_cost_inside = 0
        hard_lethal_inside = 0
        unknown_inside = 0
        high_cost_nearby = []
        c, sn = math.cos(yaw), math.sin(yaw)
        for iy in range(grid.info.height):
            cy = origin_y + (iy + 0.5) * resolution
            for ix in range(grid.info.width):
                value = int(grid.data[iy * grid.info.width + ix])
                cx = origin_x + (ix + 0.5) * resolution
                dx, dy = cx - point.x, cy - point.y
                rx = c * dx + sn * dy
                ry = -sn * dx + c * dy
                inside = x_min <= rx <= x_max and abs(ry) <= half_width
                if inside:
                    if value < 0:
                        unknown_inside += 1
                    elif value >= RELAY_FOOTPRINT_COST_THRESHOLD:
                        high_cost_inside += 1
                    if value >= 100:
                        hard_lethal_inside += 1
                elif value >= RELAY_FOOTPRINT_COST_THRESHOLD:
                    edge_x = max(x_min - rx, 0.0, rx - x_max)
                    edge_y = max(abs(ry) - half_width, 0.0)
                    clearance = math.hypot(edge_x, edge_y)
                    if clearance <= 0.50:
                        high_cost_nearby.append((clearance, value, rx, ry))

        high_cost_nearby.sort()
        relay_footprint_clear = high_cost_inside == 0 and unknown_inside == 0
        print(
            f"pose_{grid.header.frame_id}: x={point.x:.3f}, y={point.y:.3f}, yaw={yaw:.3f} rad"
        )
        print(f"odometry_velocity: linear={speed:.4f} m/s, angular={omega:.4f} rad/s")
        print(
            f"local_costmap: {grid.info.width}x{grid.info.height}, "
            f"resolution={resolution:.3f} m, frame={grid.header.frame_id}"
        )
        print(
            f"relay_footprint_gate: {'CLEAR' if relay_footprint_clear else 'BLOCKED'}, "
            f"cost>={RELAY_FOOTPRINT_COST_THRESHOLD} cells inside={high_cost_inside}, "
            f"unknown cells inside={unknown_inside}, hard lethal cells={hard_lethal_inside}"
        )
        print(
            f"front_scan_min_range_within_+/-0.45_rad: {front_min:.3f} m "
            f"(samples={len(front)})"
        )
        if high_cost_nearby:
            clearance, value, rx, ry = high_cost_nearby[0]
            print(
                f"nearest_high_cost_cell_outside_footprint: clearance={clearance:.3f} m, "
                f"drive_axle_frame=({rx:.3f},{ry:.3f}), cost={value}"
            )

        stationary = speed < 0.01 and omega < 0.01
        print(f"stationary: {'YES' if stationary else 'NO'}")
        if not freshness_ok or not relay_footprint_clear or not stationary:
            print("FAIL: preflight does not meet the guarded relay's current motion gates; remain stopped.")
            return 2
        print("PASS: fresh sensors, relay-clear footprint and stationary preflight.")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
