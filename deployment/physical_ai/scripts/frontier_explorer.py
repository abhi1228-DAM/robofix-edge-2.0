#!/usr/bin/env python3
"""Autonomous frontier exploration using live SLAM and Nav2 (Gazebo simulation)."""
from __future__ import annotations

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseArray
from nav2_msgs.action import (
    NavigateToPose, ComputePathToPose, Spin, BackUp, DriveOnHeading,
)
from builtin_interfaces.msg import Duration
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy,
)
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from frontier_geometry import (
    rank_frontiers, footprint_path_is_clear, footprint_inside_bounds,
    arena_coverage,
)


MAX_RUNTIME_S = 2400.0
MAX_GOALS = 160
GOAL_TIMEOUT_S = 180.0
MAP_WAIT_S = 30.0
MAP_REFRESH_S = 4.0
MAX_SCAN_SWEEPS = 3
SCAN_SWEEP_TIMEOUT_S = 60.0
MAX_BACKUP_RECOVERIES = 1
MAX_DRIVE_RECOVERIES = 1
DRIVE_DISTANCE_M = 0.45
DRIVE_SPEED_MPS = 0.05
DRIVE_TIMEOUT_S = 20.0
BACKUP_DISTANCE_M = 0.25
BACKUP_SPEED_MPS = 0.02
BACKUP_TIMEOUT_S = 25.0
# Gazebo inner wall faces are x=[-2.90,10.90], y=[-3.90,7.90] in world.
# The diff-drive odometry origin starts at the robot spawn (world y=2.0 m),
# so arena bounds in vehicle_blue/odom are y=[-5.90,5.90].
ARENA_INNER_BOUNDS_ODOM = (-2.90, 10.90, -5.90, 5.90)
ARENA_WALL_MARGIN_M = 0.08


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__(
            "robofix_frontier_explorer",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.map_msg = None
        self.costmap_msg = None
        self.local_costmap_msg = None
        self.local_costmap_received_at = 0.0
        self.map_version = 0
        self.stop_requested = False
        self.accept_stop_requests = False
        self.current_goal = None
        self.visited = []
        self.failed = []
        self.goals_succeeded = 0
        self.goals_attempted = 0
        self.last_frontier_count = 0
        self.last_coverage = 0.0
        self.current_candidates = []
        self.current_active = None
        self.current_state = "INITIALIZING_FRONTIER_EXPLORER"
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap",
            lambda message: setattr(self, "costmap_msg", message), 10
        )
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap",
            self.on_local_costmap, 10
        )
        self.state_pub = self.create_publisher(String, "/robofix/patrol/state", 10)
        self.frontier_pub = self.create_publisher(
            PoseArray, "/robofix/exploration/frontiers", 10
        )
        self.active_pub = self.create_publisher(
            PoseStamped, "/robofix/exploration/active_frontier", 10
        )
        self.create_subscription(
            Bool, "/robofix/patrol/stop", self.on_stop, 10
        )
        self.state_timer = self.create_timer(1.0, self.republish_state)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.path_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.spin_client = ActionClient(self, Spin, "/spin")
        self.backup_client = ActionClient(self, BackUp, "/backup")
        self.drive_client = ActionClient(self, DriveOnHeading, "/drive_on_heading")
        self.drive_recoveries = 0
        self.backup_recoveries = 0
        self.scan_sweeps = 0
        self.started_at = time.monotonic()

    def on_map(self, message):
        self.map_msg = message
        self.map_version += 1

    def on_local_costmap(self, message):
        self.local_costmap_msg = message
        self.local_costmap_received_at = time.monotonic()

    def publish_state(self, text):
        self.current_state = text
        message = String()
        message.data = text
        self.state_pub.publish(message)
        print("ROBOFIX_PATROL:" + text, flush=True)

    def republish_state(self):
        if self.current_active is not None and self.current_goal is not None:
            self.last_coverage, _, _, _ = self.map_coverage()
            try:
                px, py, _ = self.current_pose()
                target = self.current_active
                distance = math.hypot(target["x"] - px, target["y"] - py)
                self.current_state = (
                    f"EXPLORING goal={self.goals_attempted}/{MAX_GOALS} "
                    f"frontiers={len(self.current_candidates)} "
                    f"coverage={self.last_coverage:.1f}% "
                    f"target=({target['x']:.2f},{target['y']:.2f}) "
                    f"distance={distance:.1f}m "
                    f"gain_cells={target['frontier_cells']} "
                    f"clearance={target['clearance_m']:.2f}m"
                )
            except Exception:
                pass
        message = String()
        message.data = self.current_state
        self.state_pub.publish(message)
        self._publish_frontier_messages()

    def publish_frontiers(self, candidates, active=None):
        self.current_candidates = list(candidates[:80])
        self.current_active = dict(active) if active is not None else None
        self._publish_frontier_messages()

    def _publish_frontier_messages(self):
        array = PoseArray()
        array.header.frame_id = "map"
        array.header.stamp = self.get_clock().now().to_msg()
        for candidate in self.current_candidates:
            pose = PoseStamped().pose
            pose.position.x = float(candidate["x"])
            pose.position.y = float(candidate["y"])
            pose.orientation.z = math.sin(candidate["yaw"] / 2.0)
            pose.orientation.w = math.cos(candidate["yaw"] / 2.0)
            array.poses.append(pose)
        self.frontier_pub.publish(array)
        if self.current_active is not None:
            active = self.current_active
            target = PoseStamped()
            target.header = array.header
            target.pose.position.x = float(active["x"])
            target.pose.position.y = float(active["y"])
            target.pose.orientation.z = math.sin(active["yaw"] / 2.0)
            target.pose.orientation.w = math.cos(active["yaw"] / 2.0)
            self.active_pub.publish(target)

    def on_stop(self, message):
        if message.data:
            # A one-shot stop publication from a previous dashboard session
            # can be discovered while this node is still joining the ROS graph.
            # Ignore startup-time stale stop events; accept operator stops only
            # after live map, TF and Nav2 action servers are ready.
            if not self.accept_stop_requests:
                self.publish_state("IGNORED_STOP_EVENT_DURING_READINESS")
                return
            self.stop_requested = True
            self.publish_state("STOP_REQUESTED_BY_OPERATOR")
            if self.current_goal is not None:
                self.current_goal.cancel_goal_async()

    def current_pose(self):
        transform = self.tf_buffer.lookup_transform(
            "map", "vehicle_blue/drive_axle", rclpy.time.Time()
        )
        point = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return float(point.x), float(point.y), yaw

    def map_coverage(self):
        if self.map_msg is None:
            return 0.0, 0, 0, 0
        m = self.map_msg
        try:
            transform = self.tf_buffer.lookup_transform(
                "vehicle_blue/odom", "map", rclpy.time.Time()
            ).transform
            t, q = transform.translation, transform.rotation
            tf_yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y),
                1 - 2 * (q.y * q.y + q.z * q.z),
            )
            origin_q = m.info.origin.orientation
            origin_yaw = math.atan2(
                2 * (origin_q.w * origin_q.z + origin_q.x * origin_q.y),
                1 - 2 * (origin_q.y * origin_q.y + origin_q.z * origin_q.z),
            )
            metrics = arena_coverage(
                m.info.width, m.info.height, m.info.resolution,
                m.info.origin.position.x, m.info.origin.position.y, m.data,
                (t.x, t.y, tf_yaw), ARENA_INNER_BOUNDS_ODOM,
                origin_yaw=origin_yaw,
            )
            return (
                metrics["coverage_pct"], metrics["free_cells"],
                metrics["occupied_cells"], metrics["unknown_cells"],
            )
        except Exception as exc:
            self.get_logger().warning(
                f"Arena coverage unavailable until map-to-odom TF is ready: {exc}"
            )
            expected = max(1, int(math.ceil(13.8 / m.info.resolution))
                           * int(math.ceil(11.8 / m.info.resolution)))
            return 0.0, 0, 0, expected

    def detect(self):
        if self.map_msg is None:
            return []
        px, py, _ = self.current_pose()
        m = self.map_msg
        candidates = rank_frontiers(
            m.info.width,
            m.info.height,
            m.info.resolution,
            m.info.origin.position.x,
            m.info.origin.position.y,
            m.data,
            px,
            py,
            self.visited,
            self.failed,
            # Candidate centres may be nearer to obstacle inflation than the
            # whole footprint. The independent Nav2-path footprint check below
            # is the actual hard safety gate, so avoid discarding every useful
            # frontier merely because its centre is within an arbitrary margin.
            min_clearance_m=0.50,
            min_goal_distance_m=0.60,
            max_goal_distance_m=9.0,
            min_cluster_size=3,
            # Return a broad pool before wall filtering. The highest-gain
            # frontiers can lie beyond arena walls or behind an obstacle; a
            # small pre-filter limit can hide lower-ranked reachable regions.
            max_results=200,
            obstacle_data=(
                self.costmap_msg.data
                if self.costmap_msg is not None
                and self.costmap_msg.info.width == m.info.width
                and self.costmap_msg.info.height == m.info.height
                and abs(self.costmap_msg.info.resolution - m.info.resolution) < 1e-6
                and abs(self.costmap_msg.info.origin.position.x - m.info.origin.position.x) < 1e-3
                and abs(self.costmap_msg.info.origin.position.y - m.info.origin.position.y) < 1e-3
                else None
            ),
            obstacle_threshold=80,
        )
        # SLAM's map frame can be translated/rotated relative to Gazebo's
        # odometry/world frame. Convert each candidate before checking it
        # against the actual arena wall inner faces; never chase unknown cells
        # beyond the simulated room boundaries.
        try:
            map_to_odom = self.tf_buffer.lookup_transform(
                "vehicle_blue/odom", "map", rclpy.time.Time()
            )
            translation = map_to_odom.transform.translation
            rotation = map_to_odom.transform.rotation
            tf_yaw = math.atan2(
                2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z),
            )
            c, sn = math.cos(tf_yaw), math.sin(tf_yaw)
            bounded = []
            rejected_bounds = 0
            for candidate in candidates:
                odom_x = translation.x + c * candidate["x"] - sn * candidate["y"]
                odom_y = translation.y + sn * candidate["x"] + c * candidate["y"]
                odom_yaw = tf_yaw + candidate["yaw"]
                if footprint_inside_bounds(
                    odom_x, odom_y, odom_yaw,
                    ARENA_INNER_BOUNDS_ODOM,
                    margin_m=ARENA_WALL_MARGIN_M,
                ):
                    bounded.append(candidate)
                else:
                    rejected_bounds += 1
            # Keep a bounded number of top in-arena candidates for Nav2 path
            # validation. Failed targets are remembered and deprioritized on
            # the next map refresh, so deeper candidates can be tried later.
            candidates = bounded[:20]
            if rejected_bounds:
                self.publish_state(
                    f"ARENA_BOUNDARY_FILTER rejected={rejected_bounds} "
                    f"outside wall-safe footprint bounds; remaining={len(candidates)}"
                )
        except Exception as exc:
            # A missing transform is not permission to guess a world pose.
            self.publish_state(f"ARENA_BOUNDARY_FILTER_WAITING_FOR_MAP_ODOM_TF: {exc}")
            candidates = []
        self.last_frontier_count = len(candidates)
        self.publish_frontiers(candidates)
        return candidates

    def wait_for_map_and_tf(self):
        deadline = time.monotonic() + MAP_WAIT_S
        last_report = 0.0
        last_reason = "waiting for first messages"
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.10)
            if self.map_msg is None:
                last_reason = "waiting for /map"
            elif self.costmap_msg is None:
                last_reason = "waiting for /global_costmap/costmap"
            else:
                m, c = self.map_msg.info, self.costmap_msg.info
                aligned = (
                    self.costmap_msg.header.frame_id == "map"
                    and c.width == m.width and c.height == m.height
                    and abs(c.resolution - m.resolution) < 1e-6
                    and abs(c.origin.position.x - m.origin.position.x) < 1e-3
                    and abs(c.origin.position.y - m.origin.position.y) < 1e-3
                )
                if not aligned:
                    last_reason = (
                        f"map/global-costmap not aligned: "
                        f"map={m.width}x{m.height}@{m.resolution:.3f} "
                        f"costmap={c.width}x{c.height}@{c.resolution:.3f} "
                        f"frame={self.costmap_msg.header.frame_id}"
                    )
                else:
                    try:
                        self.current_pose()
                        self.accept_stop_requests = True
                        self.publish_state("READY: live SLAM map, global costmap and map-to-robot TF verified")
                        return True
                    except Exception as exc:
                        last_reason = f"map-to-robot TF unavailable: {exc}"
            if time.monotonic() - last_report >= 3.0:
                self.publish_state(f"READINESS: {last_reason}")
                last_report = time.monotonic()
        self.publish_state(f"READINESS_TIMEOUT after {MAP_WAIT_S:.0f}s: {last_reason}")
        return False

    @staticmethod
    def pose_yaw(pose):
        q = pose.orientation
        return math.atan2(2 * (q.w * q.z + q.x * q.y),
                          1 - 2 * (q.y * q.y + q.z * q.z))

    def path_is_safe(self, target):
        """Use Nav2 planner and full footprint against current global costmap."""
        if not self.path_client.wait_for_server(timeout_sec=2.0):
            return False, "compute_path_to_pose unavailable"
        request = ComputePathToPose.Goal()
        request.goal = PoseStamped()
        request.goal.header.frame_id = "map"
        request.goal.header.stamp = self.get_clock().now().to_msg()
        request.goal.pose.position.x = float(target["x"])
        request.goal.pose.position.y = float(target["y"])
        request.goal.pose.orientation.z = math.sin(target["yaw"] / 2.0)
        request.goal.pose.orientation.w = math.cos(target["yaw"] / 2.0)
        request.use_start = False
        future = self.path_client.send_goal_async(request)
        deadline = time.monotonic() + 8.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested or not future.done():
            return False, "path planning response timed out"
        handle = future.result()
        if handle is None or not handle.accepted:
            return False, "planner rejected path request"
        result_future = handle.get_result_async()
        deadline = time.monotonic() + 8.0
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested or not result_future.done():
            handle.cancel_goal_async()
            return False, "path computation timed out"
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or not result.result.path.poses:
            return False, f"Nav2 planner returned status {result.status} or an empty path"
        path = result.result.path
        if path.header.frame_id != "map":
            return False, f"Nav2 returned path in unexpected frame {path.header.frame_id!r}"
        grid = self.costmap_msg
        if grid.header.frame_id != "map":
            return False, f"global costmap frame is {grid.header.frame_id!r}, expected map"
        poses = [
            (p.pose.position.x, p.pose.position.y, self.pose_yaw(p.pose))
            for p in path.poses
        ]
        # Keep the hard path gate on the global map, which is in the planner's
        # map frame. The rolling local LiDAR costmap is consumed by DWB to bend
        # around newly observed obstacles; treating every local obstacle on the
        # unmodified global path as a hard rejection prevented local replanning.
        # The live footprint itself must still be clear before a goal is sent,
        # and send_frontier() continuously checks it while the robot moves.
        current_clear, current_detail = self.current_footprint_is_clear()
        if not current_clear:
            return False, f"current robot footprint is not clear: {current_detail}"
        clear, max_cost = footprint_path_is_clear(
            poses,
            grid.info.width, grid.info.height, grid.info.resolution,
            grid.info.origin.position.x, grid.info.origin.position.y, grid.data,
            # Reject the inscribed/high-inflation band as well as hard lethal
            # cells. DWB can have zero valid trajectories when the physical
            # footprint is pressed into this band, even though the global path
            # contains no cost-100 cell.
            lethal_threshold=90,
        )
        if not clear:
            return False, (
                f"global full-footprint path enters inflated safety band "
                f"(cost >= 90; max sampled cost {max_cost})"
            )
        return True, (
            f"Global full-footprint path verified: {len(poses)} poses; "
            f"live local LiDAR avoidance remains active in Nav2 DWB "
            f"({current_detail})"
        )

    def current_footprint_is_clear(self):
        grid = self.local_costmap_msg
        if grid is None:
            return False, "local costmap unavailable"
        try:
            transform = self.tf_buffer.lookup_transform(
                grid.header.frame_id, "vehicle_blue/drive_axle", rclpy.time.Time()
            )
        except Exception as exc:
            return False, f"local footprint transform unavailable: {exc}"
        point = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z),
        )
        clear, max_cost = footprint_path_is_clear(
            [(point.x, point.y, yaw)],
            grid.info.width, grid.info.height, grid.info.resolution,
            grid.info.origin.position.x, grid.info.origin.position.y, grid.data,
            # Treat the high-inflation / inscribed band and unknown cells as
            # no-go for the current full chassis footprint.
            lethal_threshold=90,
            unknown_is_blocked=True,
        )
        if not clear:
            return False, f"actual footprint intersects inflated safety band (cost >= 90; max {max_cost})"
        return True, f"actual footprint clear of inflated safety band (max {max_cost})"

    def send_frontier(self, target, index):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(target["x"])
        goal.pose.pose.position.y = float(target["y"])
        goal.pose.pose.orientation.z = math.sin(target["yaw"] / 2.0)
        goal.pose.pose.orientation.w = math.cos(target["yaw"] / 2.0)

        self.current_active = dict(target)
        self._publish_frontier_messages()
        self.publish_state(
            f"EXPLORING goal={index}/{MAX_GOALS} "
            f"frontiers={self.last_frontier_count} "
            f"coverage={self.last_coverage:.1f}% "
            f"target=({target['x']:.2f},{target['y']:.2f}) "
            f"distance={target['distance_m']:.1f}m "
            f"gain_cells={target['frontier_cells']} "
            f"clearance={target['clearance_m']:.2f}m"
        )
        future = self.client.send_goal_async(goal)
        deadline = time.monotonic() + 12.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested:
            return "CANCELED"
        if not future.done():
            return "GOAL_RESPONSE_TIMEOUT"
        self.current_goal = future.result()
        if self.current_goal is None or not self.current_goal.accepted:
            self.current_goal = None
            return "REJECTED"

        result_future = self.current_goal.get_result_async()
        deadline = time.monotonic() + GOAL_TIMEOUT_S
        next_safety_check = time.monotonic()
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
            if time.monotonic() >= next_safety_check:
                next_safety_check = time.monotonic() + 0.25
                clear, safety_detail = self.current_footprint_is_clear()
                if not clear:
                    self.publish_state(f"SAFETY_STOP: {safety_detail}")
                    self.current_goal.cancel_goal_async()
                    cancel_deadline = time.monotonic() + 5.0
                    while time.monotonic() < cancel_deadline and not result_future.done():
                        rclpy.spin_once(self, timeout_sec=0.10)
                    self.current_goal = None
                    return "SAFETY_FOOTPRINT_OVERLAP"
        if self.stop_requested:
            self.current_goal.cancel_goal_async()
            cancel_deadline = time.monotonic() + 5.0
            while time.monotonic() < cancel_deadline:
                rclpy.spin_once(self, timeout_sec=0.10)
            self.current_goal = None
            return "CANCELED"
        if not result_future.done():
            self.current_goal.cancel_goal_async()
            cancel_deadline = time.monotonic() + 5.0
            while time.monotonic() < cancel_deadline:
                rclpy.spin_once(self, timeout_sec=0.10)
            self.current_goal = None
            return "TIMEOUT"
        result = result_future.result()
        self.current_goal = None
        return "SUCCEEDED" if result.status == GoalStatus.STATUS_SUCCEEDED else f"FAILED_STATUS_{result.status}"

    def drive_forward_scout(self):
        """Move a short distance forward using Nav2's collision-aware DriveOnHeading behavior."""
        if self.drive_recoveries >= MAX_DRIVE_RECOVERIES:
            return False
        clear, detail = self.current_footprint_is_clear()
        if not clear:
            self.publish_state(f"DRIVE_SCOUT_BLOCKED: {detail}")
            return False
        if not self.drive_client.wait_for_server(timeout_sec=3.0):
            self.publish_state("DRIVE_SCOUT_UNAVAILABLE: Nav2 DriveOnHeading action server not ready")
            return False
        self.drive_recoveries += 1
        self.publish_state(
            f"DRIVE_SCOUT recovery={self.drive_recoveries}/{MAX_DRIVE_RECOVERIES} "
            f"distance={DRIVE_DISTANCE_M:.2f}m speed={DRIVE_SPEED_MPS:.2f}m/s "
            "using Nav2 collision-aware DriveOnHeading"
        )
        goal = DriveOnHeading.Goal()
        goal.target.x = DRIVE_DISTANCE_M
        goal.target.y = 0.0
        goal.target.z = 0.0
        goal.speed = DRIVE_SPEED_MPS
        goal.time_allowance = Duration(sec=int(DRIVE_TIMEOUT_S), nanosec=0)
        future = self.drive_client.send_goal_async(goal)
        deadline = time.monotonic() + 8.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested or not future.done():
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.publish_state("DRIVE_SCOUT_REJECTED")
            return False
        result_future = handle.get_result_async()
        deadline = time.monotonic() + DRIVE_TIMEOUT_S
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
            clear, detail = self.current_footprint_is_clear()
            if not clear:
                self.publish_state(f"DRIVE_SCOUT_SAFETY_STOP: {detail}")
                handle.cancel_goal_async()
                return False
        if self.stop_requested:
            handle.cancel_goal_async()
            return False
        if not result_future.done():
            handle.cancel_goal_async()
            self.publish_state("DRIVE_SCOUT_TIMEOUT")
            return False
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.publish_state(f"DRIVE_SCOUT_ABORTED status={result.status}")
            return False
        self.publish_state(
            f"DRIVE_SCOUT_COMPLETE recovery={self.drive_recoveries}/{MAX_DRIVE_RECOVERIES}; "
            "waiting for SLAM to integrate new observations"
        )
        refresh_until = time.monotonic() + MAP_REFRESH_S
        while time.monotonic() < refresh_until and rclpy.ok() and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.15)
        return True

    def backup_clearance(self):
        """Use Nav2's collision-aware BackUp behavior to leave a tight footprint boundary."""
        if self.backup_recoveries >= MAX_BACKUP_RECOVERIES:
            return False
        clear, detail = self.current_footprint_is_clear()
        if not clear:
            self.publish_state(f"BACKUP_BLOCKED: {detail}")
            return False
        if not self.backup_client.wait_for_server(timeout_sec=3.0):
            self.publish_state("BACKUP_UNAVAILABLE: Nav2 BackUp action server not ready")
            return False
        self.backup_recoveries += 1
        self.publish_state(
            f"BACKING_UP recovery={self.backup_recoveries}/{MAX_BACKUP_RECOVERIES} "
            f"distance={BACKUP_DISTANCE_M:.2f}m speed={BACKUP_SPEED_MPS:.2f}m/s "
            "using Nav2 collision-aware BackUp"
        )
        goal = BackUp.Goal()
        # BackUp's action implementation converts positive target.x/speed to
        # negative linear velocity and runs its own projected collision check.
        goal.target.x = BACKUP_DISTANCE_M
        goal.target.y = 0.0
        goal.target.z = 0.0
        goal.speed = BACKUP_SPEED_MPS
        goal.time_allowance = Duration(sec=int(BACKUP_TIMEOUT_S), nanosec=0)
        future = self.backup_client.send_goal_async(goal)
        deadline = time.monotonic() + 8.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested or not future.done():
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.publish_state("BACKUP_REJECTED")
            return False
        result_future = handle.get_result_async()
        deadline = time.monotonic() + BACKUP_TIMEOUT_S
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
            clear, detail = self.current_footprint_is_clear()
            if not clear:
                self.publish_state(f"BACKUP_SAFETY_STOP: {detail}")
                handle.cancel_goal_async()
                return False
        if self.stop_requested:
            handle.cancel_goal_async()
            return False
        if not result_future.done():
            handle.cancel_goal_async()
            self.publish_state("BACKUP_TIMEOUT")
            return False
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.publish_state(f"BACKUP_ABORTED status={result.status}")
            return False
        self.publish_state(
            f"BACKUP_COMPLETE recovery={self.backup_recoveries}/{MAX_BACKUP_RECOVERIES}; "
            "refreshing costmaps and frontier candidates"
        )
        refresh_until = time.monotonic() + MAP_REFRESH_S
        while time.monotonic() < refresh_until and rclpy.ok() and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.15)
        return True

    def scan_sweep(self):
        """Rotate in place with Nav2's collision-aware Spin behavior to expose occluded space."""
        if self.scan_sweeps >= MAX_SCAN_SWEEPS:
            return False
        clear, detail = self.current_footprint_is_clear()
        if not clear:
            self.publish_state(f"SCAN_SWEEP_BLOCKED: {detail}")
            return False
        if not self.spin_client.wait_for_server(timeout_sec=3.0):
            self.publish_state("SCAN_SWEEP_UNAVAILABLE: Nav2 Spin action server not ready")
            return False
        self.scan_sweeps += 1
        self.publish_state(
            f"SCANNING_360 sweep={self.scan_sweeps}/{MAX_SCAN_SWEEPS} "
            "using Nav2 collision-aware in-place rotation"
        )
        goal = Spin.Goal()
        goal.target_yaw = 2.0 * math.pi
        goal.time_allowance = Duration(sec=int(SCAN_SWEEP_TIMEOUT_S), nanosec=0)
        future = self.spin_client.send_goal_async(goal)
        deadline = time.monotonic() + 8.0
        while not future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
        if self.stop_requested or not future.done():
            return False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.publish_state("SCAN_SWEEP_REJECTED")
            return False
        result_future = handle.get_result_async()
        deadline = time.monotonic() + SCAN_SWEEP_TIMEOUT_S
        while not result_future.done() and time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.10)
            clear, detail = self.current_footprint_is_clear()
            if not clear:
                self.publish_state(f"SCAN_SWEEP_SAFETY_STOP: {detail}")
                handle.cancel_goal_async()
                return False
        if self.stop_requested:
            handle.cancel_goal_async()
            return False
        if not result_future.done():
            handle.cancel_goal_async()
            self.publish_state("SCAN_SWEEP_TIMEOUT")
            return False
        result = result_future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.publish_state(f"SCAN_SWEEP_ABORTED status={result.status}")
            return False
        self.publish_state(
            f"SCAN_SWEEP_COMPLETE sweep={self.scan_sweeps}/{MAX_SCAN_SWEEPS}; "
            "waiting for SLAM to integrate the new 360-degree view"
        )
        refresh_until = time.monotonic() + MAP_REFRESH_S
        while time.monotonic() < refresh_until and rclpy.ok() and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=0.15)
        return True

    def run(self):
        self.publish_state("WAITING_FOR_LIVE_SLAM_MAP_AND_TF")
        if not self.wait_for_map_and_tf():
            self.publish_state("FAILED: live map or map-to-robot TF unavailable")
            return 2
        if not self.client.wait_for_server(timeout_sec=15.0):
            self.publish_state("FAILED: Nav2 NavigateToPose action server unavailable")
            return 2
        if not self.path_client.wait_for_server(timeout_sec=15.0):
            self.publish_state("FAILED: Nav2 path-planning action server unavailable")
            return 2
        self.accept_stop_requests = True
        self.publish_state("READY: accepting operator stop requests; starting frontier search")

        empty_frontier_rounds = 0
        no_safe_path_rounds = 0
        while rclpy.ok() and not self.stop_requested:
            if time.monotonic() - self.started_at > MAX_RUNTIME_S:
                self.publish_state(
                    f"TIME_LIMIT_REACHED goals={self.goals_succeeded} "
                    f"coverage={self.last_coverage:.1f}%"
                )
                break
            if self.goals_attempted >= MAX_GOALS:
                self.publish_state(
                    f"GOAL_LIMIT_REACHED goals={self.goals_succeeded} "
                    f"coverage={self.last_coverage:.1f}%"
                )
                break

            self.last_coverage, free, occupied, unknown = self.map_coverage()
            candidates = self.detect()
            if not candidates:
                empty_frontier_rounds += 1
                self.publish_state(
                    f"CHECKING_FOR_MORE_FRONTIERS round={empty_frontier_rounds}/3 "
                    f"coverage={self.last_coverage:.1f}% "
                    f"free={free} occupied={occupied} unknown={unknown}"
                )
                self.publish_frontiers([])
                if empty_frontier_rounds >= 3:
                    if self.backup_recoveries < MAX_BACKUP_RECOVERIES and self.backup_clearance():
                        empty_frontier_rounds = 0
                        no_safe_path_rounds = 0
                        continue
                    if self.scan_sweeps < MAX_SCAN_SWEEPS and self.scan_sweep():
                        empty_frontier_rounds = 0
                        continue
                    if self.drive_recoveries < MAX_DRIVE_RECOVERIES and self.drive_forward_scout():
                        empty_frontier_rounds = 0
                        no_safe_path_rounds = 0
                        continue
                    if self.last_coverage >= 95.0 and unknown <= max(100, int(0.05 * (free + occupied + unknown))):
                        final_state = "EXPLORATION_COMPLETE"
                    else:
                        final_state = "EXPLORATION_BLOCKED_INCOMPLETE"
                    self.publish_state(
                        f"{final_state} no_reachable_frontiers "
                        f"goals_succeeded={self.goals_succeeded}/{self.goals_attempted} "
                        f"scan_sweeps={self.scan_sweeps} coverage={self.last_coverage:.1f}% "
                        f"free={free} occupied={occupied} unknown={unknown}"
                    )
                    break
                wait_until = time.monotonic() + MAP_REFRESH_S
                while time.monotonic() < wait_until and rclpy.ok() and not self.stop_requested:
                    rclpy.spin_once(self, timeout_sec=0.15)
                continue

            empty_frontier_rounds = 0
            target = None
            for candidate in candidates:
                if self.stop_requested:
                    break
                safe, reason = self.path_is_safe(candidate)
                if safe:
                    target = candidate
                    self.publish_state(
                        f"PATH_VALIDATED target=({candidate['x']:.2f},{candidate['y']:.2f}) "
                        f"distance={candidate['distance_m']:.1f}m {reason}"
                    )
                    break
                self.failed.append((candidate["x"], candidate["y"]))
                self.failed = self.failed[-6:]
                self.publish_state(
                    f"FRONTIER_REJECTED path_safety={reason} "
                    f"target=({candidate['x']:.2f},{candidate['y']:.2f}); checking next frontier"
                )
            if self.stop_requested:
                break
            if target is not None:
                no_safe_path_rounds = 0
            if target is None:
                no_safe_path_rounds += 1
                self.publish_state(
                    f"NO_FOOTPRINT_SAFE_PATHS round={no_safe_path_rounds}/3 "
                    f"frontiers={len(candidates)} coverage={self.last_coverage:.1f}%"
                )
                self.publish_frontiers([])
                if no_safe_path_rounds >= 3:
                    if self.backup_recoveries < MAX_BACKUP_RECOVERIES and self.backup_clearance():
                        no_safe_path_rounds = 0
                        empty_frontier_rounds = 0
                        continue
                    if self.scan_sweeps < MAX_SCAN_SWEEPS and self.scan_sweep():
                        no_safe_path_rounds = 0
                        continue
                    if self.drive_recoveries < MAX_DRIVE_RECOVERIES and self.drive_forward_scout():
                        no_safe_path_rounds = 0
                        empty_frontier_rounds = 0
                        continue
                    if self.last_coverage >= 95.0 and unknown <= max(
                        100, int(0.05 * (free + occupied + unknown))
                    ):
                        final_state = "EXPLORATION_COMPLETE"
                    else:
                        final_state = "EXPLORATION_BLOCKED_INCOMPLETE"
                    self.publish_state(
                        f"{final_state} no_footprint_safe_frontier_paths "
                        f"goals_succeeded={self.goals_succeeded}/{self.goals_attempted} "
                        f"scan_sweeps={self.scan_sweeps} coverage={self.last_coverage:.1f}%"
                    )
                    break
                wait_until = time.monotonic() + MAP_REFRESH_S
                while time.monotonic() < wait_until and rclpy.ok() and not self.stop_requested:
                    rclpy.spin_once(self, timeout_sec=0.15)
                continue
            self.goals_attempted += 1
            outcome = self.send_frontier(target, self.goals_attempted)
            self.current_active = None
            self._publish_frontier_messages()
            self.last_coverage, _, _, _ = self.map_coverage()
            if outcome == "SUCCEEDED":
                self.goals_succeeded += 1
                self.visited.append((target["x"], target["y"]))
                self.visited = self.visited[-100:]
                # A successful move ends the previous recovery episode.
                self.backup_recoveries = 0
                self.drive_recoveries = 0
                self.publish_state(
                    f"FRONTIER_REACHED goals={self.goals_succeeded}/{self.goals_attempted} "
                    f"frontiers={self.last_frontier_count} "
                    f"coverage={self.last_coverage:.1f}% "
                    f"pose=({target['x']:.2f},{target['y']:.2f})"
                )
            elif outcome == "CANCELED":
                self.publish_state("EXPLORATION_STOPPED_BY_OPERATOR")
                break
            else:
                self.failed.append((target["x"], target["y"]))
                self.failed = self.failed[-6:]
                self.publish_state(
                    f"FRONTIER_SKIPPED outcome={outcome} "
                    f"target=({target['x']:.2f},{target['y']:.2f}) "
                    f"goals={self.goals_succeeded}/{self.goals_attempted} "
                    "reason=Nav2 did not verify safe arrival; trying another frontier"
                )
                # A global path may be valid while fresh rolling LiDAR reveals
                # an obstacle too close for DWB to maneuver around. Back away
                # using Nav2's collision-checked BackUp behavior before choosing
                # the next frontier; never issue an unguarded velocity command.
                if (
                    outcome != "CANCELED"
                    and self.backup_recoveries < MAX_BACKUP_RECOVERIES
                    and self.backup_clearance()
                ):
                    self.publish_state(
                        f"REPOSITIONED_AFTER_FAILED_FRONTIER "
                        f"backup_recovery={self.backup_recoveries}; "
                        "refreshing the live map before selecting another target"
                    )

            # Give SLAM time to integrate newly observed scans before ranking
            # the next frontier. This prevents repeatedly choosing stale edges.
            refresh_until = time.monotonic() + MAP_REFRESH_S
            while time.monotonic() < refresh_until and rclpy.ok() and not self.stop_requested:
                rclpy.spin_once(self, timeout_sec=0.15)

        if self.stop_requested:
            self.publish_state(
                f"EXPLORATION_STOPPED_BY_OPERATOR goals={self.goals_succeeded} "
                f"coverage={self.last_coverage:.1f}%"
            )
            return 1
        return 0


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        code = node.run()
        hold_until = time.monotonic() + 60.0
        while rclpy.ok() and time.monotonic() < hold_until:
            rclpy.spin_once(node, timeout_sec=0.20)
        return code
    except Exception as exc:
        node.publish_state(f"FAILED: {type(exc).__name__}: {exc}")
        hold_until = time.monotonic() + 15.0
        while rclpy.ok() and time.monotonic() < hold_until:
            rclpy.spin_once(node, timeout_sec=0.20)
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
