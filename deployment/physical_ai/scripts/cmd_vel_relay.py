#!/usr/bin/env python3
"""Fail-closed, freshness- and footprint-gated Nav2 velocity relay (Gazebo only)."""
from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from frontier_geometry import footprint_path_is_clear
from sensor_freshness import evaluate_received_ages
from velocity_safety import allow_motion_command, clamp_nav2_command


class GuardedVelocityRelay(Node):
    COSTMAP_MAX_AGE_SECONDS = 1.5
    ODOMETRY_MAX_AGE_SECONDS = 1.0
    LIDAR_MAX_AGE_SECONDS = 1.0
    FOOTPRINT_COST_THRESHOLD = 90

    def __init__(self) -> None:
        super().__init__(
            "robofix_nav2_cmd_vel_relay",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(
            Twist, "/model/vehicle_blue/cmd_vel", qos
        )
        self.create_subscription(Twist, "/cmd_vel", self.on_command, qos)
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self.on_costmap, 1
        )
        self.create_subscription(
            Odometry, "/model/vehicle_blue/odometry", self.on_odometry, 10
        )
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            LaserScan, "/model/vehicle_blue/scan_filtered", self.on_lidar, sensor_qos
        )
        self.create_subscription(Bool, "/robofix/patrol/stop", self.on_stop, 10)
        self.status_publisher = self.create_publisher(String, "/robofix/safety/status", 10)
        self.last_reported_status: tuple[str, str] | None = None

        self.costmap: OccupancyGrid | None = None
        self.odometry: Odometry | None = None
        self.last_received = {"costmap": None, "odometry": None, "lidar": None}
        self.last_message_stamp = {"costmap": None, "odometry": None, "lidar": None}
        self.operator_stop_active = False
        self.last_command_time: float | None = None
        self.watchdog_period = 0.10
        self.timeout_seconds = 0.50
        self.last_block_log = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.create_timer(self.watchdog_period, self.watchdog)
        self.get_logger().info(
            "Fail-closed relay ready. Non-zero Nav2 commands require fresh local "
            "costmap, odometry and filtered LiDAR plus a clear full robot footprint."
        )

    @staticmethod
    def _stamp_seconds(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0

    def on_costmap(self, message: OccupancyGrid) -> None:
        self.costmap = message
        self.last_received["costmap"] = time.monotonic()
        self.last_message_stamp["costmap"] = self._stamp_seconds(message.header.stamp)

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message
        self.last_received["odometry"] = time.monotonic()
        self.last_message_stamp["odometry"] = self._stamp_seconds(message.header.stamp)

    def on_lidar(self, message: LaserScan) -> None:
        self.last_received["lidar"] = time.monotonic()
        self.last_message_stamp["lidar"] = self._stamp_seconds(message.header.stamp)

    def _message_stamp_ages(self) -> dict:
        now_ros = self.get_clock().now().nanoseconds / 1_000_000_000.0
        if now_ros <= 0:
            return {name: None for name in self.last_message_stamp}
        return {
            name: None if stamp is None else now_ros - stamp
            for name, stamp in self.last_message_stamp.items()
        }

    def publish_safety_status(self, code: str, detail: str) -> None:
        state = (code, detail)
        if state == self.last_reported_status:
            return
        message = String()
        message.data = f"{code}: {detail}"
        self.status_publisher.publish(message)
        self.last_reported_status = state

    def on_stop(self, message: Bool) -> None:
        self.operator_stop_active = bool(message.data)
        if self.operator_stop_active:
            self._publish_zero()
            self.publish_safety_status("BLOCKED", "operator stop is active")
            self.get_logger().warning("Operator stop received; relay is holding zero velocity.")
        else:
            self.publish_safety_status("IDLE", "operator stop cleared; safety gates still apply")
            self.get_logger().info("Operator stop cleared; safety gates still apply.")

    def _publish_zero(self) -> None:
        self.publisher.publish(Twist())
        self.last_command_time = None

    def _freshness(self) -> dict:
        return evaluate_received_ages(
            self.last_received,
            time.monotonic(),
            {
                "costmap": self.COSTMAP_MAX_AGE_SECONDS,
                "odometry": self.ODOMETRY_MAX_AGE_SECONDS,
                "lidar": self.LIDAR_MAX_AGE_SECONDS,
            },
            stamp_ages_sec=self._message_stamp_ages(),
        )

    def _current_footprint_is_clear(self) -> tuple[bool, str]:
        grid = self.costmap
        if grid is None or self.odometry is None:
            return False, "local costmap or odometry has not arrived"
        if grid.info.width <= 0 or grid.info.height <= 0 or grid.info.resolution <= 0:
            return False, "local costmap geometry is invalid"
        try:
            transform = self.tf_buffer.lookup_transform(
                grid.header.frame_id,
                "vehicle_blue/drive_axle",
                Time(),
            )
        except Exception as exc:
            return False, f"robot-to-costmap transform unavailable: {type(exc).__name__}"
        point = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        clear, max_cost = footprint_path_is_clear(
            [(float(point.x), float(point.y), float(yaw))],
            grid.info.width,
            grid.info.height,
            grid.info.resolution,
            grid.info.origin.position.x,
            grid.info.origin.position.y,
            grid.data,
            lethal_threshold=self.FOOTPRINT_COST_THRESHOLD,
            unknown_is_blocked=True,
        )
        if not clear:
            return False, f"footprint overlaps costmap safety band (maximum cost {max_cost})"
        return True, f"footprint clear (maximum sampled cost {max_cost})"

    def _motion_gate(self) -> tuple[bool, str]:
        freshness = self._freshness()
        footprint_clear, footprint_reason = self._current_footprint_is_clear()
        return allow_motion_command(
            freshness,
            footprint_clear,
            operator_stop_active=self.operator_stop_active,
        )[0], self._gate_reason(freshness, footprint_clear, footprint_reason)

    def _gate_reason(self, freshness: dict, footprint_clear: bool, footprint_reason: str) -> str:
        if self.operator_stop_active:
            return "operator stop is active"
        for name, item in freshness.get("sources", {}).items():
            if item.get("status") != "LIVE":
                return f"{name} is {item.get('status', 'UNAVAILABLE')}"
        if not footprint_clear:
            return footprint_reason
        return "fresh sensors and clear footprint"

    def on_command(self, message: Twist) -> None:
        output = Twist()
        output.linear.x, output.angular.z = clamp_nav2_command(
            message.linear.x, message.angular.z
        )
        nonzero = abs(output.linear.x) > 1e-6 or abs(output.angular.z) > 1e-6
        if not nonzero:
            self._publish_zero()
            if not self.operator_stop_active:
                self.publish_safety_status("IDLE", "zero-velocity command")
            return

        permitted, reason = self._motion_gate()
        if not permitted:
            self._publish_zero()
            self.publish_safety_status("BLOCKED", reason)
            now = time.monotonic()
            if now - self.last_block_log >= 1.0:
                self.get_logger().warning(f"Motion command blocked: {reason}")
                self.last_block_log = now
            return

        self.publisher.publish(output)
        self.last_command_time = time.monotonic()
        self.publish_safety_status("MOTION_ALLOWED", reason)

    def watchdog(self) -> None:
        if self.last_command_time is None:
            return
        if time.monotonic() - self.last_command_time > self.timeout_seconds:
            self._publish_zero()
            self.publish_safety_status("BLOCKED", "velocity watchdog expired")
            self.get_logger().warning("Velocity watchdog expired; zero velocity published.")

def main() -> None:
    rclpy.init()
    node = GuardedVelocityRelay()
    try:
        rclpy.spin(node)
    finally:
        node._publish_zero()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
