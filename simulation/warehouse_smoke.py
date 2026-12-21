"""Stationary, read-only Warehouse V2 runtime checks (ROS 2 imported only on demand)."""
import argparse
import json
import math
import sys
import time

REQUIRED_MODELS = {"vehicle_blue", "warehouse_rack_row_a", "warehouse_rack_row_b", "loading_conveyor"}


def check_scene(payload):
    names = {p.get("name") for p in payload.get("pose", [])}
    missing = REQUIRED_MODELS - names
    legacy = {name for name in names if isinstance(name, str) and name.startswith("obstacle_")}
    if missing or legacy:
        raise ValueError(f"Wrong world: missing={sorted(missing)}, legacy={sorted(legacy)}")
    return sorted(REQUIRED_MODELS)


def check_stamps(series, expected_rate=None):
    if len(series) < 5 or not all(math.isfinite(s) for s in series):
        raise ValueError("Insufficient or invalid timestamp samples")
    if any(b <= a for a, b in zip(series, series[1:])):
        raise ValueError("Duplicate or backward simulation timestamp")
    duration = series[-1] - series[0]
    rate = (len(series) - 1) / duration
    if expected_rate and not 0.75 * expected_rate <= rate <= 1.25 * expected_rate:
        raise ValueError(f"Simulation-time rate {rate:.2f} Hz, expected approximately {expected_rate} Hz")
    return rate


def check_streams(stamps):
    rates = {name: check_stamps(stamps[name], expected)
             for name, expected in (("clock", None), ("scan", 10), ("odom", 20))}
    for name in ("scan", "odom"):
        if abs(stamps[name][-1] - stamps["clock"][-1]) > 1.0:
            raise ValueError(f"{name} is more than one simulation second from /clock")
    return rates


def run_ros():
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node = rclpy.create_node("robofix_warehouse_smoke")
    stamps = {"clock": [], "scan": [], "odom": []}
    topics = {"clock": "/clock", "scan": "/model/vehicle_blue/scan",
              "odom": "/model/vehicle_blue/odometry"}
    def stamp(name, value):
        stamps[name].append(value.sec + value.nanosec / 1e9)
    try:
        node.create_subscription(Clock, topics["clock"], lambda m: stamp("clock", m.clock), qos_profile_sensor_data)
        node.create_subscription(LaserScan, topics["scan"], lambda m: stamp("scan", m.header.stamp), qos_profile_sensor_data)
        node.create_subscription(Odometry, topics["odom"], lambda m: stamp("odom", m.header.stamp), qos_profile_sensor_data)
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if all(len(v) >= 5 and v[-1] - v[0] >= 3.0 for v in stamps.values()):
                break
        counts = {name: node.count_publishers(topic) for name, topic in topics.items()}
        if any(count != 1 for count in counts.values()):
            raise ValueError(f"Expected one ROS publisher per stream: {counts}")
        if any(len(v) < 5 or v[-1] - v[0] < 3.0 for v in stamps.values()):
            raise ValueError("Did not receive three seconds of advancing simulation time")
        rates = check_streams(stamps)
        print(json.dumps({"status": "PASS", "publisher_counts": counts,
                          "samples": {k: len(v) for k, v in stamps.items()},
                          "simulation_time_hz": rates}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["scene", "ros"])
    args = parser.parse_args()
    try:
        if args.mode == "scene":
            print("Warehouse scene verified:", ", ".join(check_scene(json.load(sys.stdin))))
        else:
            run_ros()
    except (ValueError, KeyError, TypeError, RuntimeError) as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
