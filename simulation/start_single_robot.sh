#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CONTAINER="autofleet-desktop"
WORLD="${ROOT}/simulation/robofix_single_robot.sdf"
AUTOFLEET_PACKAGE="${AUTOFLEET_NAVIGATION_PACKAGE:-${ROOT}/simulation/dependencies/autofleet_navigation}"
RESTART=0
if [[ "${1:-}" == "--restart" ]]; then
  RESTART=1
elif [[ -n "${1:-}" ]]; then
  echo "Usage: $0 [--restart]"
  exit 2
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "Docker is required."
  exit 1
fi

if ! docker inspect "$CONTAINER" >/dev/null 2>&1; then
  echo "Creating '$CONTAINER' from the checked-in Compose definition..."
  docker compose -f "$ROOT/compose.simulation.yaml" up -d --build autofleet-desktop
elif [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" != "true" ]]; then
  docker start "$CONTAINER" >/dev/null
fi

if [[ ! -d "$AUTOFLEET_PACKAGE" ]]; then
  echo "Missing pinned autofleet_navigation package: $AUTOFLEET_PACKAGE" >&2
  echo "Run ./scripts/bootstrap_simulation.sh to prepare the pinned dependency." >&2
  exit 1
fi

docker exec --user ubuntu "$CONTAINER" mkdir -p /home/ubuntu/autofleet_ws/src
docker cp "$AUTOFLEET_PACKAGE" "${CONTAINER}:/home/ubuntu/autofleet_ws/src/" >/dev/null
docker exec --user root "$CONTAINER" chown -R ubuntu:ubuntu /home/ubuntu/autofleet_ws
docker exec --user ubuntu "$CONTAINER" bash -lc '
  source /opt/ros/humble/setup.bash
  cd /home/ubuntu/autofleet_ws
  colcon build --symlink-install --packages-select autofleet_navigation
'

if [[ "$RESTART" == "1" ]]; then
  echo "Restarting only the named RoboFix Gazebo server and its ROS-Gazebo bridge..."
  # Use root for cleanup so a legacy root-owned simulator/bridge from an
  # earlier manual launch cannot survive a restart and publish a second clock.
  # The patterns are intentionally restricted to this deployment's named
  # Gazebo world and its dedicated ROS bridge / TF launch processes.
  docker exec --user root "$CONTAINER" bash -lc '
    pkill -f "[i]gn gazebo -s -r /tmp/robofix_single_robot.sdf" 2>/dev/null || true
    pkill -f "[/]opt/ros/humble/bin/ros2 run ros_gz_bridge parameter_bridge" 2>/dev/null || true
    pkill -f "[/]opt/ros/humble/lib/ros_gz_bridge/parameter_bridge" 2>/dev/null || true
    pkill -f "[/]opt/ros/humble/bin/ros2 launch autofleet_navigation physical_ai_sensors.launch.py" 2>/dev/null || true
    pkill -f "[/]home/ubuntu/autofleet_ws/install/autofleet_navigation/lib/autofleet_navigation/odom_tf_broadcaster" 2>/dev/null || true
    pkill -f "[/]opt/ros/humble/lib/tf2_ros/static_transform_publisher" 2>/dev/null || true
  '
  sleep 2
fi

docker cp "$WORLD" "${CONTAINER}:/tmp/robofix_single_robot.sdf" >/dev/null

# Start one detached Gazebo server. Docker's detached exec owns the process
# lifecycle; nohup inside a non-detached exec can leave the server orphaned.
if ! docker exec --user ubuntu "$CONTAINER" bash -lc 'pgrep -f "[i]gn gazebo -s -r /tmp/robofix_single_robot.sdf" >/dev/null'; then
  docker exec -d --user ubuntu "$CONTAINER" bash -lc 'export DISPLAY=:1 LIBGL_ALWAYS_SOFTWARE=1; exec ign gazebo -s -r /tmp/robofix_single_robot.sdf >/tmp/robofix_gazebo.log 2>&1'
fi

# Wait for the real Gazebo LiDAR topic before starting the ROS bridge.
for attempt in {1..15}; do
  if docker exec --user ubuntu "$CONTAINER" ign topic -l 2>/dev/null | grep -qx "/model/vehicle_blue/scan"; then
    break
  fi
  sleep 1
done
if ! docker exec --user ubuntu "$CONTAINER" ign topic -l 2>/dev/null | grep -qx "/model/vehicle_blue/scan"; then
  echo "Gazebo LiDAR did not become available. Check autofleet-desktop:/tmp/robofix_gazebo.log." >&2
  docker exec --user ubuntu "$CONTAINER" tail -60 /tmp/robofix_gazebo.log >&2 || true
  exit 1
fi

# One bridge process exposes blue odometry, velocity and real LiDAR scans.
# This creates a control channel but sends no velocity command.
if ! docker exec --user ubuntu "$CONTAINER" pgrep -f "[/]opt/ros/humble/lib/ros_gz_bridge/parameter_bridge" >/dev/null 2>&1; then
  docker exec --user ubuntu "$CONTAINER" bash -lc '
    source /opt/ros/humble/setup.bash
    nohup ros2 run ros_gz_bridge parameter_bridge \
      "/model/vehicle_blue/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
      "/model/vehicle_blue/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
      "/model/vehicle_blue/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan" \
      "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
      >/tmp/robofix_bridge.log 2>&1 </dev/null &
  '
fi

# Launch the odometry->base and base->LiDAR TF publishers from AutoFleet-Edge.
if ! docker exec --user ubuntu "$CONTAINER" bash -lc 'pgrep -f "[/]opt/ros/humble/bin/ros2 launch autofleet_navigation physical_ai_sensors.launch.py" >/dev/null'; then
  docker exec --user ubuntu "$CONTAINER" bash -lc '
    source /opt/ros/humble/setup.bash
    source /home/ubuntu/autofleet_ws/install/setup.bash
    nohup ros2 launch autofleet_navigation physical_ai_sensors.launch.py \
      start_gazebo:=false start_bridge:=false \
      >/tmp/autofleet_sensors_launch.log 2>&1 </dev/null &
  '
fi

echo "RoboFix single-robot Gazebo environment started. No movement command was sent."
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
  echo "ROS-Gazebo bridge is verified through live odometry, LiDAR, command and clock topic endpoints below."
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
  grep -q "Publisher count: 1" <<< "$odom_info"
  grep -q "Subscription count: 1" <<< "$cmd_info"
  grep -q "Publisher count: 1" <<< "$scan_info"
  grep -q "Publisher count: 1" <<< "$clock_info"
  timeout 5s ros2 topic echo --once /clock >/dev/null
  timeout 5s ros2 topic echo --once /model/vehicle_blue/scan --field header >/dev/null
'
