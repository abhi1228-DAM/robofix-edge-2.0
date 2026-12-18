#!/usr/bin/env python3
"""Bounded Nav2 obstacle-course patrol in the RoboFix Gazebo simulation only."""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
from action_msgs.msg import GoalStatus
from tf2_ros import Buffer, TransformListener

from route_frames import transform_is_fresh, transform_planar_point

# Wide arena survey in the robot's spawn odometry frame. The route covers
# multiple metres and crosses distinct parts of the obstacle field. Nav2's
# live global/local costmaps and collision-aware controller choose the path.
ODOM_WAYPOINTS = [(0.0, 3.0), (2.0, 3.0), (-1.0, 3.0), (-1.0, -2.5), (0.0, -2.5)]
GOAL_TIMEOUT_S = 100.0


class ObstacleCourse(Node):
    def __init__(self):
        super().__init__(
            "robofix_nav2_obstacle_course",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, spin_thread=False)
        self.state_pub = self.create_publisher(String, "/robofix/patrol/state", 10)
        self.current_state = "STARTING"
        self.state_timer = self.create_timer(1.0, self.republish_state)
        self.stop_sub = self.create_subscription(Bool, "/robofix/patrol/stop",
                                                  self.on_stop, 10)
        self.stop_requested = False
        self.active_goal = None
        self.odom_msg = None
        self.create_subscription(
            Odometry, "/model/vehicle_blue/odometry",
            lambda msg: setattr(self, "odom_msg", msg), 10
        )

    def publish_state(self, value):
        self.current_state = value
        msg = String()
        msg.data = value
        self.state_pub.publish(msg)
        print("ROBOFIX_PATROL:" + value, flush=True)

    def republish_state(self):
        msg = String()
        msg.data = self.current_state
        self.state_pub.publish(msg)

    def on_stop(self, message):
        if message.data:
            self.stop_requested = True
            self.publish_state("STOP_REQUESTED")
            if self.active_goal is not None:
                self.active_goal.cancel_goal_async()

    def map_to_odom(self, max_age_seconds=1.0):
        """Fetch a fresh SLAM map->odom transform for this waypoint only."""
        deadline = time.monotonic() + 8.0
        last_reason = "transform unavailable"
        while time.monotonic() < deadline and rclpy.ok():
            try:
                transform = self.buffer.lookup_transform(
                    "map", "vehicle_blue/odom", rclpy.time.Time()
                )
                stamp = transform.header.stamp
                stamp_seconds = float(stamp.sec) + float(stamp.nanosec) / 1e9
                now_seconds = self.get_clock().now().nanoseconds / 1e9
                age_seconds = now_seconds - stamp_seconds
                if transform_is_fresh(age_seconds, max_age_seconds=max_age_seconds):
                    return transform, age_seconds
                last_reason = f"map->odom transform is stale or future-dated (age={age_seconds:.3f}s)"
            except Exception as exc:
                last_reason = f"map->odom transform unavailable ({type(exc).__name__})"
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError(f"Fresh map -> vehicle_blue/odom transform unavailable: {last_reason}")

    @staticmethod
    def transform_xy(transform, x, y):
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y),
                         1 - 2*(q.y*q.y + q.z*q.z))
        x_map, y_map = transform_planar_point(x, y, t.x, t.y, yaw)
        return x_map, y_map, yaw

    def send_waypoint(self, index, x_odom, y_odom, transform, transform_age_seconds):
        x_map, y_map, yaw_map = self.transform_xy(transform, x_odom, y_odom)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x_map)
        goal.pose.pose.position.y = float(y_map)
        goal.pose.pose.orientation.z = math.sin(yaw_map / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw_map / 2.0)

        tf_translation = transform.transform.translation
        self.publish_state(
            f"RUNNING waypoint {index}/{len(ODOM_WAYPOINTS)} "
            f"odom=({x_odom:.2f},{y_odom:.2f}) map=({x_map:.2f},{y_map:.2f}) "
            f"map_to_odom_age={transform_age_seconds:.3f}s "
            f"map_to_odom_xy=({tf_translation.x:.2f},{tf_translation.y:.2f})"
        )
        future = self.client.send_goal_async(goal)
        deadline = time.monotonic() + 12.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.stop_requested:
            return "CANCELED"
        if not future.done():
            return "GOAL_RESPONSE_TIMEOUT"
        self.active_goal = future.result()
        if self.active_goal is None or not self.active_goal.accepted:
            return "REJECTED"

        result_future = self.active_goal.get_result_async()
        deadline = time.monotonic() + GOAL_TIMEOUT_S
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.stop_requested:
            self.active_goal.cancel_goal_async()
            self.publish_state("CANCELING")
            cancel_deadline = time.monotonic() + 4.0
            while time.monotonic() < cancel_deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.active_goal = None
            return "CANCELED"
        if not result_future.done():
            self.active_goal.cancel_goal_async()
            self.active_goal = None
            return "TIMEOUT"
        result = result_future.result()
        self.active_goal = None
        return "SUCCEEDED" if result.status == GoalStatus.STATUS_SUCCEEDED else f"FAILED_STATUS_{result.status}"

    def run(self):
        self.publish_state("WAITING_FOR_NAV2")
        if not self.client.wait_for_server(timeout_sec=15.0):
            self.publish_state("FAILED: Nav2 action server unavailable")
            return 2
        odom_deadline = time.monotonic() + 6.0
        while self.odom_msg is None and time.monotonic() < odom_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.odom_msg is None:
            self.publish_state("FAILED: fresh odometry unavailable")
            return 2

        position = self.odom_msg.pose.pose.position
        orientation = self.odom_msg.pose.pose.orientation
        start_yaw = math.atan2(
            2*(orientation.w*orientation.z + orientation.x*orientation.y),
            1 - 2*(orientation.y*orientation.y + orientation.z*orientation.z),
        )
        start_x, start_y = float(position.x), float(position.y)
        if math.hypot(start_x, start_y) > 0.65 or abs(start_yaw) > 0.35:
            self.publish_state(
                f"BLOCKED: reset Gazebo to spawn before patrol "
                f"(current odom={start_x:.2f},{start_y:.2f}, yaw={start_yaw:.2f})"
            )
            return 2

        self.publish_state(
            f"START pose=({start_x:.2f},{start_y:.2f},{start_yaw:.2f}) "
            "route=SPAWN_VALIDATED"
        )
        for index, (x, y) in enumerate(ODOM_WAYPOINTS, start=1):
            if self.stop_requested:
                self.publish_state("CANCELED")
                return 1
            try:
                # SLAM may adjust map->odom after scan matching. Refresh it
                # before each waypoint instead of reusing the first transform.
                transform, transform_age_seconds = self.map_to_odom()
            except RuntimeError as exc:
                self.publish_state(f"STOPPED: waypoint {index} TF freshness gate: {exc}")
                return 1
            outcome = self.send_waypoint(index, x, y, transform, transform_age_seconds)
            if outcome != "SUCCEEDED":
                self.publish_state(f"STOPPED: waypoint {index} {outcome}")
                return 1
            self.publish_state(f"WAYPOINT {index} SUCCEEDED")
        self.publish_state("COURSE COMPLETE")
        return 0


def main():
    rclpy.init()
    node = ObstacleCourse()
    try:
        exit_code = node.run()
        # Keep the final survey state available to short-lived dashboard
        # snapshot subscribers after the last waypoint has finished.
        hold_until = time.monotonic() + 30.0
        while rclpy.ok() and time.monotonic() < hold_until:
            rclpy.spin_once(node, timeout_sec=0.2)
        return exit_code
    except Exception as exc:
        node.publish_state(f"FAILED: {type(exc).__name__}: {exc}")
        hold_until = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < hold_until:
            rclpy.spin_once(node, timeout_sec=0.2)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
