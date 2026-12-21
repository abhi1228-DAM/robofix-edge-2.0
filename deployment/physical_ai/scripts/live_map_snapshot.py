#!/usr/bin/env python3
"""Emit a compact, live SLAM / LiDAR / TF / Nav2 snapshot as one JSON line."""
import json
import math
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from action_msgs.msg import GoalStatusArray
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseArray, PoseStamped
from tf2_ros import Buffer, TransformListener
from frontier_geometry import arena_coverage
from sensor_freshness import evaluate_received_ages


class Snapshot(Node):
    def __init__(self):
        super().__init__("robofix_live_mapping_snapshot",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.session_id = uuid.uuid4().hex
        self.map_msg = None
        self.odom_msg = None
        self.scan_msg = None
        self.last_received = {"map": None, "odometry": None, "lidar": None}
        self.last_message_stamp = {"map": None, "odometry": None, "lidar": None}
        self.goal_status = None
        self.patrol_state = None
        self.safety_status = None
        self.lidar_tf_static_ok = False
        self.frontier_points = []
        self.active_frontier = None
        map_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                                reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Odometry, "/model/vehicle_blue/odometry", self.on_odom, sensor_qos)
        self.create_subscription(LaserScan, "/model/vehicle_blue/scan", self.on_scan, sensor_qos)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 self.on_goal, 10)
        self.create_subscription(String, "/robofix/patrol/state",
                                 lambda msg: setattr(self, "patrol_state", msg.data), 10)
        self.create_subscription(String, "/robofix/safety/status",
                                 lambda msg: setattr(self, "safety_status", msg.data), 10)
        self.create_subscription(PoseArray, "/robofix/exploration/frontiers",
                                 self.on_frontiers, 10)
        self.create_subscription(PoseStamped, "/robofix/exploration/active_frontier",
                                 self.on_active_frontier, 10)
        self.create_subscription(TFMessage, "/tf_static", self.on_static_tf, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

    @staticmethod
    def _stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0

    def on_map(self, msg):
        self.map_msg = msg
        self.last_received["map"] = time.monotonic()
        self.last_message_stamp["map"] = self._stamp_seconds(msg.header.stamp)

    def on_odom(self, msg):
        self.odom_msg = msg
        self.last_received["odometry"] = time.monotonic()
        self.last_message_stamp["odometry"] = self._stamp_seconds(msg.header.stamp)

    def on_scan(self, msg):
        self.scan_msg = msg
        self.last_received["lidar"] = time.monotonic()
        self.last_message_stamp["lidar"] = self._stamp_seconds(msg.header.stamp)

    def message_stamp_ages(self):
        now_ros = self.get_clock().now().nanoseconds / 1_000_000_000.0
        if now_ros <= 0:
            return {name: None for name in self.last_message_stamp}
        return {
            name: None if stamp is None else now_ros - stamp
            for name, stamp in self.last_message_stamp.items()
        }
    def on_goal(self, msg):
        if msg.status_list:
            self.goal_status = int(msg.status_list[-1].status)

    def on_frontiers(self, msg):
        self.frontier_points = [
            [float(p.position.x), float(p.position.y)] for p in msg.poses
        ]

    def on_active_frontier(self, msg):
        self.active_frontier = {
            "x": float(msg.pose.position.x), "y": float(msg.pose.position.y)
        }

    def on_static_tf(self, msg):
        for transform in msg.transforms:
            if (transform.header.frame_id == "vehicle_blue/chassis"
                    and transform.child_frame_id == "vehicle_blue/lidar_link"):
                self.lidar_tf_static_ok = True

    def build(self):
        freshness = evaluate_received_ages(
            self.last_received, time.monotonic(),
            stamp_ages_sec=self.message_stamp_ages(),
        )
        result = {"status": freshness["status"], "sensor_freshness": freshness,
                  "captured_unix": time.time(), "session_id": self.session_id, "map": None, "robot": None, "scan": None,
                  "frontiers": self.frontier_points, "active_frontier": self.active_frontier,
                  "navigation": "IDLE", "safety": self.safety_status or "WAITING_FOR_RELAY",
                  "tf": {"map_to_drive_axle": False,
                  "chassis_to_lidar": False}}
        if self.map_msg:
            m = self.map_msg
            w, h = int(m.info.width), int(m.info.height)
            stride = max(1, int(math.ceil(max(w, h) / 160)))
            out_w, out_h = int(math.ceil(w / stride)), int(math.ceil(h / stride))
            grid = []
            raw_values = [int(value) for value in m.data]
            free_cells = sum(1 for value in raw_values if 0 <= value <= 20)
            occupied_cells = sum(1 for value in raw_values if value >= 65)
            unknown_cells = sum(1 for value in raw_values if value < 0)
            for row in range(0, h, stride):
                for col in range(0, w, stride):
                    block = [
                        int(m.data[rr * w + cc])
                        for rr in range(row, min(row + stride, h))
                        for cc in range(col, min(col + stride, w))
                    ]
                    known = [value for value in block if value >= 0]
                    free = sum(1 for value in known if value <= 20)
                    occupied = sum(1 for value in known if value >= 65)
                    uncertain = sum(1 for value in known if 20 < value < 65)
                    if occupied:
                        grid.append(2)
                    elif known and len(known) / max(1, len(block)) >= 0.60 and free / len(known) >= 0.75:
                        grid.append(1)
                    elif uncertain and uncertain / max(1, len(block)) >= 0.35:
                        grid.append(3)
                    else:
                        grid.append(0)
            map_data = {
                "width": out_w, "height": out_h, "resolution": float(m.info.resolution) * stride,
                "origin_x": float(m.info.origin.position.x), "origin_y": float(m.info.origin.position.y),
                "grid": grid, "source_width": w, "source_height": h,
                "source_resolution": float(m.info.resolution),
                "free_cells": free_cells, "occupied_cells": occupied_cells,
                "unknown_cells": unknown_cells,
            }
            try:
                map_to_odom = self.tf_buffer.lookup_transform(
                    "vehicle_blue/odom", "map", rclpy.time.Time()
                ).transform
                mt, mq = map_to_odom.translation, map_to_odom.rotation
                tf_yaw = math.atan2(
                    2 * (mq.w * mq.z + mq.x * mq.y),
                    1 - 2 * (mq.y * mq.y + mq.z * mq.z),
                )
                oq = m.info.origin.orientation
                origin_yaw = math.atan2(
                    2 * (oq.w * oq.z + oq.x * oq.y),
                    1 - 2 * (oq.y * oq.y + oq.z * oq.z),
                )
                arena = arena_coverage(
                    w, h, m.info.resolution, m.info.origin.position.x,
                    m.info.origin.position.y, m.data,
                    (mt.x, mt.y, tf_yaw),
                    (-2.90, 10.90, -5.90, 5.90),
                    origin_yaw=origin_yaw,
                )
                map_data.update({
                    "arena_coverage_pct": arena["coverage_pct"],
                    "arena_expected_cells": arena["expected_cells"],
                    "arena_represented_cells": arena["represented_cells"],
                    "arena_known_cells": arena["known_cells"],
                    "arena_unknown_cells": arena["unknown_cells"],
                    "arena_missing_cells": arena["missing_from_grid_cells"],
                    "arena_free_cells": arena["free_cells"],
                    "arena_occupied_cells": arena["occupied_cells"],
                })
            except Exception:
                map_data["arena_coverage_pct"] = None
            result["map"] = map_data
        if self.odom_msg:
            p = self.odom_msg.pose.pose.position
            q = self.odom_msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            t = self.odom_msg.twist.twist
            result["odom"] = {"x": float(p.x), "y": float(p.y), "yaw": yaw,
                              "linear": float(t.linear.x), "angular": float(t.angular.z),
                              "frame": self.odom_msg.header.frame_id}
        if self.scan_msg:
            s = self.scan_msg
            pts = []
            count = len(s.ranges)
            step = max(1, count // 360)
            valid = []
            for i in range(0, count, step):
                r = float(s.ranges[i])
                if math.isfinite(r) and s.range_min <= r <= s.range_max:
                    a = s.angle_min + i * s.angle_increment
                    pts.append([round(r * math.cos(a), 3), round(r * math.sin(a), 3)])
                    valid.append(r)
            result["scan"] = {"frame": s.header.frame_id, "points": pts,
                              "sample_count": count, "valid_count": len(valid),
                              "nearest_m": min(valid) if valid else None}
        if self.patrol_state:
            result["navigation"] = self.patrol_state
        elif self.goal_status is not None:
            result["navigation"] = {0:"UNKNOWN", 1:"ACCEPTED", 2:"EXECUTING",
                                    3:"CANCELING", 4:"SUCCEEDED", 5:"CANCELED",
                                    6:"ABORTED"}.get(self.goal_status, "UNKNOWN")
        try:
            tf = self.tf_buffer.lookup_transform("map", "vehicle_blue/drive_axle",
                                                 rclpy.time.Time())
            tr = tf.transform.translation
            qr = tf.transform.rotation
            yaw = math.atan2(2*(qr.w*qr.z+qr.x*qr.y), 1-2*(qr.y*qr.y+qr.z*qr.z))
            result["robot"] = {"x": float(tr.x), "y": float(tr.y), "yaw": yaw}
            result["tf"]["map_to_drive_axle"] = True
        except Exception:
            pass
        try:
            self.tf_buffer.lookup_transform("vehicle_blue/chassis", "vehicle_blue/lidar_link",
                                            rclpy.time.Time())
            result["tf"]["chassis_to_lidar"] = True
        except Exception:
            frame_graph = self.tf_buffer.all_frames_as_yaml()
            graph_has_sensor_edge = (
                "vehicle_blue/lidar_link" in frame_graph
                and "vehicle_blue/chassis" in frame_graph
            )
            result["tf"]["chassis_to_lidar"] = (
                self.lidar_tf_static_ok or graph_has_sensor_edge
            )
        if result["map"] is None:
            result["status"] = "WAITING_FOR_SLAM_MAP"
        return result


def main():
    rclpy.init()
    node = Snapshot()
    deadline = time.monotonic() + 3.0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.08)
            inputs_ready = node.map_msg and node.odom_msg and node.scan_msg
            tf_ready = node.tf_buffer.can_transform(
                "map", "vehicle_blue/drive_axle", rclpy.time.Time()
            ) and node.tf_buffer.can_transform(
                "vehicle_blue/chassis", "vehicle_blue/lidar_link", rclpy.time.Time()
            )
            if inputs_ready and tf_ready:
                break
        print(json.dumps(node.build(), separators=(",", ":"), allow_nan=False), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
