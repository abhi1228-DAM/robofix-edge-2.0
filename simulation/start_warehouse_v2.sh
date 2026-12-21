#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CONTAINER="autofleet-desktop"
WORLD="${ROOT}/simulation/robofix_warehouse_v2.sdf"
AUTOFLEET_PACKAGE="${HOME}/autofleet-edge/ros2_ws/src/autofleet_navigation"
if [[ "$#" != 1 || "${1:-}" != "--restart" ]]; then
  echo "Warehouse V2 requires --restart to prevent conflicting simulation processes." >&2
  exit 2
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "Docker is required."
  exit 1
fi

if ! docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null | grep -qx true; then
  docker start "$CONTAINER" >/dev/null
fi

if [[ ! -d "$AUTOFLEET_PACKAGE" ]]; then
  echo "Missing integrated AutoFleet navigation package: $AUTOFLEET_PACKAGE" >&2
  echo "Keep the AutoFleet-Edge repository beside RoboFix Edge 2.0 and retry." >&2
  exit 1
fi

docker exec --user ubuntu "$CONTAINER" mkdir -p /home/ubuntu/autofleet_ws/src
docker cp "$AUTOFLEET_PACKAGE" "${CONTAINER}:/home/ubuntu/autofleet_ws/src/" >/dev/null
docker exec --user ubuntu "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  cd /home/ubuntu/autofleet_ws
  colcon build --symlink-install --packages-select autofleet_navigation
'

# Validate the exact world before interrupting the current simulation.
docker cp "$WORLD" "${CONTAINER}:/tmp/robofix_warehouse_v2.next.sdf" >/dev/null
docker exec --user ubuntu "$CONTAINER" ign sdf -k /tmp/robofix_warehouse_v2.next.sdf
docker cp "${ROOT}/simulation/warehouse_smoke.py" "${CONTAINER}:/tmp/robofix_warehouse_smoke.py" >/dev/null

# Stop only the named simulation sidecars, so old navigation goals and ROS
# time state cannot carry over into a reset. Do not launch autonomy here.
for sidecar in robofix-nav2 robofix-slam; do
  if [[ "$(docker inspect -f '{{.State.Running}}' "$sidecar" 2>/dev/null || true)" == true ]]; then
    docker stop "$sidecar" >/dev/null
  fi
done
echo "Stopping the previous RoboFix simulation (including root-owned servers)..."
docker exec --user root "$CONTAINER" bash -lc '
  pkill -TERM -f "[i]gn gazebo -s -r /tmp/robofix_(single_robot|warehouse_v2)\.sdf" || true
  pkill -TERM -f "[/]opt/ros/humble/bin/ros2 run ros_gz_bridge parameter_bridge" || true
  pkill -TERM -f "[/]opt/ros/humble/lib/ros_gz_bridge/parameter_bridge" || true
  pkill -TERM -f "[/]opt/ros/humble/bin/ros2 launch autofleet_navigation physical_ai_sensors.launch.py" || true
  pkill -TERM -f "[/]home/ubuntu/autofleet_ws/install/autofleet_navigation/lib/autofleet_navigation/odom_tf_broadcaster" || true
  pkill -TERM -f "[/]opt/ros/humble/lib/tf2_ros/static_transform_publisher" || true
  for attempt in {1..15}; do
    if ! pgrep -f "[i]gn gazebo -s|[/]opt/ros/humble/lib/ros_gz_bridge/parameter_bridge|[/]opt/ros/humble/bin/ros2 launch autofleet_navigation physical_ai_sensors.launch.py|[/]home/ubuntu/autofleet_ws/install/autofleet_navigation/lib/autofleet_navigation/odom_tf_broadcaster|[/]opt/ros/humble/lib/tf2_ros/static_transform_publisher" >/dev/null; then
      exit 0
    fi
    sleep 1
  done
  echo "Conflicting simulator or integration processes remain; refusing to start another server." >&2
  exit 1
'
# Verify transport discovery is also clear. Refuse an overlapping world.
topics="$(docker exec --user ubuntu "$CONTAINER" ign topic -l)"
if grep -Fxq "/world/diff_drive/stats" <<< "$topics"; then
  echo "Another diff_drive world is still visible; refusing to start." >&2
  exit 1
fi

docker exec --user root "$CONTAINER" mv /tmp/robofix_warehouse_v2.next.sdf /tmp/robofix_warehouse_v2.sdf
docker exec -d --user ubuntu "$CONTAINER" bash -lc 'export DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1; exec ign gazebo -s -r /tmp/robofix_warehouse_v2.sdf >/tmp/robofix_warehouse_v2.log 2>&1'

# Topic existence alone cannot distinguish Warehouse V2 from the old arena.
# Read the real model pose stream and require the rack/conveyor model names.
verify_world() {
  docker exec --user ubuntu "$CONTAINER" bash -lc '
    set -o pipefail
    timeout 5s ign topic -e -t /world/diff_drive/pose/info -n 1 --json-output |
      python3 /tmp/robofix_warehouse_smoke.py scene
  '
}
ready=0
for attempt in {1..12}; do
  if verify_world && topics="$(docker exec --user ubuntu "$CONTAINER" ign topic -l)" && grep -Fxq "/model/vehicle_blue/scan" <<< "$topics"; then
    ready=1
    break
  fi
  sleep 1
done
if [[ "$ready" != 1 ]]; then
  echo "Warehouse scene verification failed. See Gazebo log." >&2
  docker exec --user ubuntu "$CONTAINER" tail -60 /tmp/robofix_warehouse_v2.log >&2 || true
  exit 1
fi

# One bridge process exposes blue odometry, velocity and real LiDAR scans.
# This creates a control channel but sends no velocity command.
if ! docker exec --user ubuntu "$CONTAINER" pgrep -f "[/]opt/ros/humble/lib/ros_gz_bridge/parameter_bridge" >/dev/null 2>&1; then
  docker exec -d --user ubuntu "$CONTAINER" bash -lc '
    source /opt/ros/humble/setup.bash
    exec ros2 run ros_gz_bridge parameter_bridge \
      "/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
      "/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
      "/model/vehicle_blue/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" \
      "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
      >/tmp/robofix_bridge.log 2>&1 </dev/null
  '
fi

# Launch the odometry->base and base->LiDAR TF publishers from AutoFleet-Edge.
if ! docker exec --user ubuntu "$CONTAINER" bash -lc 'pgrep -f "[/]opt/ros/humble/bin/ros2 launch autofleet_navigation physical_ai_sensors.launch.py" >/dev/null'; then
  docker exec -d --user ubuntu "$CONTAINER" bash -lc '
    source /opt/ros/humble/setup.bash
    source /home/ubuntu/autofleet_ws/install/setup.bash
    exec ros2 launch autofleet_navigation physical_ai_sensors.launch.py \
      start_gazebo:=false start_bridge:=false \
      >/tmp/autofleet_sensors_launch.log 2>&1 </dev/null
  '
fi

echo "Warehouse geometry detected. Checking integration before declaring success..."
echo "Waiting for required integration nodes to appear in the ROS graph..."
docker exec --user ubuntu "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  ready=0
  for attempt in {1..20}; do
    node_list="$(ros2 node list 2>/dev/null || true)"
    if grep -qx "/autofleet_odom_tf_broadcaster" <<< "$node_list" &&
       grep -qx "/autofleet_lidar_static_tf" <<< "$node_list"; then
      ready=1
      break
    fi
    sleep 1
  done
  if [[ "$ready" != "1" ]]; then
    echo "Required integration nodes did not become ready within 20 seconds." >&2
    ros2 node list >&2 || true
    echo "--- sensor launch log ---" >&2
    tail -80 /tmp/autofleet_sensors_launch.log >&2 || true
    exit 1
  fi
  topic_list="$(ros2 topic list)"
  if grep -q "/model/vehicle_green/" <<< "$topic_list"; then
    echo "Legacy two-robot ROS topics are still active. Stop the old diff_drive demo and reset the ROS graph before using the single-robot workflow." >&2
    exit 1
  fi
  node_list="$(ros2 node list)"
  echo "--- Required integration nodes ---"
  for required_node in /autofleet_odom_tf_broadcaster /autofleet_lidar_static_tf; do
    if ! grep -qx "$required_node" <<< "$node_list"; then
      echo "Missing required integration node: $required_node" >&2
      echo "See /tmp/autofleet_sensors_launch.log inside the container." >&2
      exit 1
    fi
    echo "$required_node"
  done
  echo "Checking ROS-Gazebo endpoint counts..."
  echo "--- Blue robot topics ---"
  grep "/model/vehicle_blue/" <<< "$topic_list"
  echo "--- Odometry publisher ---"
  odom_info="$(ros2 topic info /model/vehicle_blue/odometry)"
  echo "$odom_info"
  echo "--- Velocity subscriber ---"
  cmd_info="$(ros2 topic info /model/vehicle_blue/cmd_vel)"
  echo "$cmd_info"
  echo "--- LiDAR publisher ---"
  scan_info="$(ros2 topic info /model/vehicle_blue/scan)"
  echo "$scan_info"
  echo "--- Simulation clock ---"
  clock_info="$(ros2 topic info /clock)"
  echo "$clock_info"
  grep -qx "Publisher count: 1" <<< "$odom_info"
  grep -qx "Subscription count: 1" <<< "$cmd_info"
  grep -qx "Publisher count: 1" <<< "$scan_info"
  grep -qx "Publisher count: 1" <<< "$clock_info"
'

# A second world verification after bridge startup prevents a stale-topic
# false positive. Check a single active server and simultaneous ROS timestamps.
docker exec --user root "$CONTAINER" bash -lc '
  mapfile -t servers < <(pgrep -af "[i]gn gazebo -s")
  [[ "${#servers[@]}" == 1 && "${servers[0]}" == *"/tmp/robofix_warehouse_v2.sdf"* ]]
'
verify_world
docker exec --user ubuntu "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  timeout 20s python3 /tmp/robofix_warehouse_smoke.py ros
'
echo "WAREHOUSE V2 VERIFIED: unique server, correct models, synchronized ROS streams."
echo "No motion command or navigation goal was sent. Autonomy sidecars remain stopped."
