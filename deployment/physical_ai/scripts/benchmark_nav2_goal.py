#!/usr/bin/env python3
"""Run one short, safety-gated Nav2 goal in the RoboFix Gazebo simulation."""
from __future__ import annotations

import argparse
import csv
import math
import os
import time
from pathlib import Path

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from frontier_geometry import footprint_path_is_clear


COSTMAP_MAX_AGE_S = 1.5
ODOMETRY_MAX_AGE_S = 1.0
LIDAR_MAX_AGE_S = 1.0
STOPPED_SPEED_THRESHOLD = 0.02
FOOTPRINT_COST_THRESHOLD = 90


class Nav2GoalBenchmark(Node):
    def __init__(self) -> None:
        super().__init__(
            "robofix_nav2_goal_benchmark",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.parameters_client = self.create_client(
            GetParameters, "/controller_server/get_parameters"
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.local_costmap: OccupancyGrid | None = None
        self.odometry: Odometry | None = None
        self.filtered_lidar: LaserScan | None = None
        self.received_at = {"costmap": None, "odometry": None, "lidar": None}
        self.message_stamps = {"costmap": None, "odometry": None, "lidar": None}
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.on_costmap, 1)
        self.create_subscription(Odometry, "/model/vehicle_blue/odometry", self.on_odometry, 10)
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, "/model/vehicle_blue/scan_filtered", self.on_lidar, sensor_qos)

    @staticmethod
    def stamp_seconds(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0

    def on_costmap(self, message: OccupancyGrid) -> None:
        self.local_costmap = message
        self.received_at["costmap"] = time.monotonic()
        self.message_stamps["costmap"] = self.stamp_seconds(message.header.stamp)

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message
        self.received_at["odometry"] = time.monotonic()
        self.message_stamps["odometry"] = self.stamp_seconds(message.header.stamp)

    def on_lidar(self, message: LaserScan) -> None:
        self.filtered_lidar = message
        self.received_at["lidar"] = time.monotonic()
        self.message_stamps["lidar"] = self.stamp_seconds(message.header.stamp)

    def goal_tolerance(self, timeout: float = 10.0) -> float:
        if not self.parameters_client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("Controller parameter service is unavailable")
        request = GetParameters.Request()
        request.names = ["goal_checker.xy_goal_tolerance"]
        future = self.parameters_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("Could not read Nav2 XY goal tolerance")
        values = future.result().values
        if len(values) != 1 or not math.isfinite(values[0].double_value):
            raise RuntimeError("Nav2 returned an invalid XY goal tolerance")
        return float(values[0].double_value)

    def map_pose(self):
        transform = self.tf_buffer.lookup_transform(
            "map", "vehicle_blue/drive_axle", Time()
        )
        p = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        return float(p.x), float(p.y), yaw

    def freshness(self) -> dict:
        now = time.monotonic()
        limits = {
            "costmap": COSTMAP_MAX_AGE_S,
            "odometry": ODOMETRY_MAX_AGE_S,
            "lidar": LIDAR_MAX_AGE_S,
        }
        now_ros = self.get_clock().now().nanoseconds / 1_000_000_000.0
        ages = {}
        stamp_ages = {}
        statuses = {}
        for source, limit in limits.items():
            received = self.received_at[source]
            receive_age = None if received is None else max(0.0, now - received)
            stamp = self.message_stamps[source]
            stamp_age = None if now_ros <= 0 or stamp is None else now_ros - stamp
            ages[source] = None if receive_age is None else round(receive_age, 3)
            stamp_ages[source] = None if stamp_age is None else round(stamp_age, 3)
            if receive_age is None or stamp_age is None:
                statuses[source] = "UNAVAILABLE"
            elif stamp_age < 0:
                statuses[source] = "INVALID"
            elif receive_age > limit or stamp_age > limit:
                statuses[source] = "STALE"
            else:
                statuses[source] = "LIVE"
        overall = "LIVE" if all(value == "LIVE" for value in statuses.values()) else (
            "STALE" if "STALE" in statuses.values() else "UNAVAILABLE"
        )
        return {"status": overall, "sources": statuses,
                "ages_sec": ages, "message_stamp_ages_sec": stamp_ages}

    def footprint_is_clear(self) -> tuple[bool, str]:
        grid = self.local_costmap
        if grid is None:
            return False, "local costmap unavailable"
        try:
            transform = self.tf_buffer.lookup_transform(
                grid.header.frame_id, "vehicle_blue/drive_axle", Time()
            )
        except Exception as exc:
            return False, f"footprint transform unavailable: {type(exc).__name__}"
        p = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        clear, max_cost = footprint_path_is_clear(
            [(float(p.x), float(p.y), float(yaw))],
            grid.info.width,
            grid.info.height,
            grid.info.resolution,
            grid.info.origin.position.x,
            grid.info.origin.position.y,
            grid.data,
            lethal_threshold=FOOTPRINT_COST_THRESHOLD,
            unknown_is_blocked=True,
        )
        if not clear:
            return False, f"footprint blocked or unknown (maximum sampled cost {max_cost})"
        return True, f"current footprint clear (maximum sampled cost {max_cost})"

    def stationary(self) -> tuple[bool, float | None, float | None]:
        if self.odometry is None:
            return False, None, None
        linear = float(self.odometry.twist.twist.linear.x)
        angular = float(self.odometry.twist.twist.angular.z)
        valid = math.isfinite(linear) and math.isfinite(angular)
        return (
            valid and abs(linear) <= STOPPED_SPEED_THRESHOLD and abs(angular) <= STOPPED_SPEED_THRESHOLD,
            linear if math.isfinite(linear) else None,
            angular if math.isfinite(angular) else None,
        )


def append_trial(path: Path, row: dict[str, object]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    exists = path.exists()
    with path.open("a", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(row.keys()), lineterminator="\n")
        if not exists:
            writer.writeheader()
        writer.writerow(row)


def wait_for_safe_start(node: Nav2GoalBenchmark, timeout_s: float = 8.0) -> tuple[float, float, float, dict]:
    deadline = time.monotonic() + timeout_s
    last_reason = "waiting for sensor messages"
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.10)
        health = node.freshness()
        if health["status"] != "LIVE":
            last_reason = f"sensor freshness gate: {health}"
            continue
        stopped, linear, angular = node.stationary()
        if not stopped:
            last_reason = f"robot not stationary (linear={linear}, angular={angular})"
            continue
        clear, detail = node.footprint_is_clear()
        if not clear:
            last_reason = detail
            continue
        try:
            pose = node.map_pose()
        except Exception as exc:
            last_reason = f"map-to-robot TF unavailable: {type(exc).__name__}"
            continue
        return (*pose, health)
    raise RuntimeError(f"Safe start preflight failed: {last_reason}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float, default=0.20)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--max-position-overshoot", type=float, default=0.15)
    parser.add_argument("--max-yaw-deviation", type=float, default=0.50)
    parser.add_argument("--csv", default=os.environ.get(
        "ROBOFIX_TRIALS_CSV", "/maps/nav2_goal_trials.csv"
    ))
    args = parser.parse_args()
    if not math.isfinite(args.distance) or not 0.10 <= args.distance <= 0.30:
        parser.error("--distance must be between 0.10 and 0.30 metres")
    if not math.isfinite(args.timeout) or not 5.0 <= args.timeout <= 60.0:
        parser.error("--timeout must be between 5 and 60 seconds")
    distance = args.distance

    rclpy.init()
    node = Nav2GoalBenchmark()
    csv_path = Path(args.csv)
    try:
        start_x, start_y, start_yaw, start_health = wait_for_safe_start(node)
        if not node.client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("NavigateToPose action server did not become available")
        xy_tolerance = node.goal_tolerance()

        goal_x = start_x + distance * math.cos(start_yaw)
        goal_y = start_y + distance * math.sin(start_yaw)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = math.sin(start_yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(start_yaw / 2.0)

        started = time.monotonic()
        send_future = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=15.0)
        if not send_future.done() or send_future.result() is None:
            raise RuntimeError("Timed out while submitting the Nav2 action goal")
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            raise RuntimeError("Nav2 rejected the simulation goal")

        result_future = goal_handle.get_result_async()
        run_deadline = time.monotonic() + args.timeout
        cancel_reason = ""
        while not result_future.done() and time.monotonic() < run_deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            health = node.freshness()
            if health["status"] != "LIVE":
                cancel_reason = f"SENSOR_{health['status']}"
                break
            clear, detail = node.footprint_is_clear()
            if not clear:
                cancel_reason = "FOOTPRINT_SAFETY_GATE"
                print(f"Safety cancellation reason: {detail}", flush=True)
                break
            try:
                live_x, live_y, live_yaw = node.map_pose()
            except Exception:
                continue
            live_displacement = math.hypot(live_x - start_x, live_y - start_y)
            live_yaw_error = abs(
                (live_yaw - start_yaw + math.pi) % (2.0 * math.pi) - math.pi
            )
            if live_displacement > distance + max(0.05, args.max_position_overshoot):
                cancel_reason = "OVERSHOOT"
                break
            if live_yaw_error > max(0.10, args.max_yaw_deviation):
                cancel_reason = "YAW_DEVIATION"
                break

        if cancel_reason:
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=5.0)
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=5.0)
            action_status = f"SAFETY_CANCELLED_{cancel_reason}"
        elif not result_future.done():
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel_future, timeout_sec=5.0)
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=5.0)
            action_status = "TIMEOUT"
        else:
            result = result_future.result()
            action_status = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(
                int(result.status), f"STATUS_{result.status}"
            )

        settle_until = time.monotonic() + 1.0
        final_x, final_y, final_yaw = start_x, start_y, start_yaw
        while time.monotonic() < settle_until:
            try:
                final_x, final_y, final_yaw = node.map_pose()
            except Exception:
                pass
            rclpy.spin_once(node, timeout_sec=0.05)

        final_health = node.freshness()
        final_clear, final_footprint_reason = node.footprint_is_clear()
        final_stationary, final_linear, final_angular = node.stationary()
        position_error = math.hypot(final_x - goal_x, final_y - goal_y)
        yaw_error = abs(
            (final_yaw - start_yaw + math.pi) % (2.0 * math.pi) - math.pi
        )
        achieved_displacement = math.hypot(final_x - start_x, final_y - start_y)
        elapsed = time.monotonic() - started
        goal_verified = (
            action_status == "SUCCEEDED"
            and position_error <= xy_tolerance
            and final_health["status"] == "LIVE"
            and final_stationary
            and final_clear
        )

        row = {
            "timestamp_unix": round(time.time(), 3),
            "action_status": action_status,
            "goal_completion_verified": int(goal_verified),
            "distance_requested_m": round(distance, 4),
            "xy_goal_tolerance_m": round(xy_tolerance, 4),
            "start_costmap_age_s": start_health["ages_sec"]["costmap"],
            "start_odometry_age_s": start_health["ages_sec"]["odometry"],
            "start_lidar_age_s": start_health["ages_sec"]["lidar"],
            "start_x_map_m": round(start_x, 4),
            "start_y_map_m": round(start_y, 4),
            "start_yaw_rad": round(start_yaw, 4),
            "goal_x_map_m": round(goal_x, 4),
            "goal_y_map_m": round(goal_y, 4),
            "final_x_map_m": round(final_x, 4),
            "final_y_map_m": round(final_y, 4),
            "final_yaw_rad": round(final_yaw, 4),
            "achieved_displacement_m": round(achieved_displacement, 4),
            "final_position_error_m": round(position_error, 4),
            "final_yaw_error_rad": round(yaw_error, 4),
            "elapsed_wall_s": round(elapsed, 3),
            "final_costmap_age_s": final_health["ages_sec"]["costmap"],
            "final_odometry_age_s": final_health["ages_sec"]["odometry"],
            "final_lidar_age_s": final_health["ages_sec"]["lidar"],
            "final_costmap_stamp_age_s": final_health["message_stamp_ages_sec"]["costmap"],
            "final_odometry_stamp_age_s": final_health["message_stamp_ages_sec"]["odometry"],
            "final_lidar_stamp_age_s": final_health["message_stamp_ages_sec"]["lidar"],
            "final_linear_velocity_mps": final_linear,
            "final_angular_velocity_radps": final_angular,
            "final_footprint_clear": int(final_clear),
            "final_stationary": int(final_stationary),
            "final_footprint_reason": final_footprint_reason,
        }
        append_trial(csv_path, row)

        for key, value in row.items():
            print(f"{key}: {value}")
        print(f"trial_csv: {csv_path}")
        return 0 if goal_verified else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
