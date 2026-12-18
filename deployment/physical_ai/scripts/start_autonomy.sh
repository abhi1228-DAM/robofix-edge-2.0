#!/usr/bin/env bash
set -euo pipefail

PHYSICAL_AI_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_ROOT="$(cd "$PHYSICAL_AI_DIR/../.." && pwd)"
CONFIG_DIR="$PHYSICAL_AI_DIR/config"
LAUNCH_DIR="$PHYSICAL_AI_DIR/launch"
SCRIPT_DIR="$PHYSICAL_AI_DIR/scripts"
MAP_DIR="$PROJECT_ROOT/data/maps"
SIM_CONTAINER="${SIM_CONTAINER:-autofleet-desktop}"

command -v docker >/dev/null 2>&1 || {
  echo "ERROR: Docker is not available." >&2
  exit 1
}

if [[ "$(docker inspect -f '{{.State.Running}}' "$SIM_CONTAINER" 2>/dev/null || true)" != "true" ]]; then
  echo "ERROR: '$SIM_CONTAINER' is not running. Start the existing single-robot Gazebo simulation first." >&2
  exit 1
fi

mkdir -p "$MAP_DIR"

SIM_TOPICS="$(docker exec --user ubuntu "$SIM_CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash && timeout 10 ros2 topic list' 2>/dev/null || true)"
for topic in /model/vehicle_blue/scan /model/vehicle_blue/odometry /model/vehicle_blue/cmd_vel /clock /tf; do
  if ! grep -Fxq "$topic" <<<"$SIM_TOPICS"; then
    echo "ERROR: simulator topic '$topic' is not visible. Current topics:" >&2
    printf '%s\n' "$SIM_TOPICS" >&2
    exit 1
  fi
done

# Topic discovery alone is insufficient: require live simulation time and odometry.
if ! docker exec --user ubuntu "$SIM_CONTAINER" bash -lc 'source /opt/ros/humble/setup.bash && timeout 5 ros2 topic echo --once /clock >/dev/null && timeout 5 ros2 topic echo --once /model/vehicle_blue/odometry >/dev/null'; then
  echo "ERROR: Gazebo clock or odometry is not publishing fresh messages. Check the world-clock bridge and simulator." >&2
  exit 1
fi

# Start the separate Gazebo GUI client when the VNC desktop is available.
# Set START_GAZEBO_GUI=0 for a deliberately headless run.
if [[ "${START_GAZEBO_GUI:-1}" == "1" ]]; then
  "$SCRIPT_DIR/start_gazebo_gui.sh"
fi

# Replace only the autonomy sidecars created by this deployment.
docker rm -f robofix-nav2 robofix-slam >/dev/null 2>&1 || true

# The Gazebo bridge uses Fast DDS. Cyclone DDS has been tested to exchange
# LaserScan, OccupancyGrid and TF with it; Nav2 lifecycle services also work
# reliably when all autonomy-sidecar nodes use Cyclone DDS.
COMMON_ARGS=(
  --network "container:$SIM_CONTAINER"
  --env ROS_DOMAIN_ID=0
  --env ROS_LOCALHOST_ONLY=0
  --env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
)

echo "Starting the LiDAR self-filter and SLAM Toolbox..."
docker run -d \
  --name robofix-slam \
  "${COMMON_ARGS[@]}" \
  --volume "$CONFIG_DIR/slam_toolbox.yaml:/config/slam_toolbox.yaml:ro" \
  --volume "$SCRIPT_DIR/scan_self_filter.py:/config/scan_self_filter.py:ro" \
  --volume "$SCRIPT_DIR/scan_geometry.py:/config/scan_geometry.py:ro" \
  --volume "$SCRIPT_DIR/live_map_snapshot.py:/config/live_map_snapshot.py:ro" \
  --volume "$SCRIPT_DIR/sensor_freshness.py:/config/sensor_freshness.py:ro" \
  --volume "$SCRIPT_DIR/live_map_monitor.py:/config/live_map_monitor.py:ro" \
  --volume "$SCRIPT_DIR/frontier_geometry.py:/config/frontier_geometry.py:ro" \
  --volume "$MAP_DIR:/maps" \
  --entrypoint bash \
  husarion/slam-toolbox:humble \
  -lc 'source /opt/ros/humble/setup.bash && (python3 /config/scan_self_filter.py >/tmp/scan_self_filter.log 2>&1 &) && exec ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/config/slam_toolbox.yaml use_sim_time:=true' >/dev/null

FILTER_READY=0
for _ in $(seq 1 25); do
  FILTER_INFO="$(docker exec robofix-slam bash -lc 'source /opt/ros/humble/setup.bash && timeout 3 ros2 topic info /model/vehicle_blue/scan_filtered' 2>/dev/null || true)"
  if grep -q 'Publisher count: 1' <<<"$FILTER_INFO"; then
    FILTER_READY=1
    break
  fi
  sleep 1
done

if [[ "$FILTER_READY" != "1" ]]; then
  echo "ERROR: LiDAR self-filter did not publish /model/vehicle_blue/scan_filtered." >&2
  docker logs --tail 120 robofix-slam >&2 || true
  docker exec robofix-slam bash -lc 'cat /tmp/scan_self_filter.log 2>/dev/null || true' >&2 || true
  exit 1
fi

SLAM_READY=0
for _ in $(seq 1 30); do
  if docker exec robofix-slam bash -lc 'source /opt/ros/humble/setup.bash && timeout 3 ros2 node list' 2>/dev/null | grep -Fxq /slam_toolbox; then
    SLAM_READY=1
    break
  fi
  sleep 1
done

if [[ "$SLAM_READY" != "1" ]]; then
  echo "ERROR: SLAM Toolbox did not become visible. Recent logs:" >&2
  docker logs --tail 120 robofix-slam >&2 || true
  exit 1
fi

echo "SLAM Toolbox node is visible. Waiting for the first occupancy-grid map..."
MAP_READY=0
for _ in $(seq 1 60); do
  MAP_INFO="$(docker exec robofix-slam bash -lc 'source /opt/ros/humble/setup.bash && timeout 3 ros2 topic info /map' 2>/dev/null || true)"
  if grep -q 'Publisher count: 1' <<<"$MAP_INFO"; then
    MAP_READY=1
    break
  fi
  sleep 1
done

if [[ "$MAP_READY" != "1" ]]; then
  echo "ERROR: SLAM Toolbox did not publish /map. Recent logs:" >&2
  docker logs --tail 160 robofix-slam >&2 || true
  exit 1
fi

echo "SLAM map publisher is ready. Starting the persistent dashboard snapshot monitor..."
docker exec -d robofix-slam bash -lc '
  source /opt/ros/humble/setup.bash
  exec python3 /config/live_map_monitor.py --output /maps/.robofix_live_snapshot.json --publish-hz 2.0 >>/tmp/live_map_monitor.log 2>&1
' >/dev/null

SNAPSHOT_READY=0
for _ in $(seq 1 15); do
  if docker exec robofix-slam test -s /maps/.robofix_live_snapshot.json 2>/dev/null; then
    SNAPSHOT_READY=1
    break
  fi
  sleep 1
done

if [[ "$SNAPSHOT_READY" != "1" ]]; then
  echo "ERROR: Persistent live mapping snapshot monitor did not create its output." >&2
  docker exec robofix-slam tail -80 /tmp/live_map_monitor.log >&2 || true
  exit 1
fi

echo "Persistent dashboard snapshot monitor is publishing. Starting Nav2..."
docker run -d \
  --name robofix-nav2 \
  "${COMMON_ARGS[@]}" \
  --health-cmd "bash -lc 'source /opt/ros/humble/setup.bash && python3 /config/nav2_healthcheck.py'" \
  --health-interval 10s \
  --health-timeout 5s \
  --health-start-period 30s \
  --health-retries 5 \
  --volume "$CONFIG_DIR/nav2_params.yaml:/config/nav2_params.yaml:ro" \
  --volume "$LAUNCH_DIR/nav2_with_robot.launch.py:/config/nav2_with_robot.launch.py:ro" \
  --volume "$LAUNCH_DIR/navigate_to_pose_w_replanning_and_recovery.xml:/config/navigate_to_pose_w_replanning_and_recovery.xml:ro" \
  --volume "$LAUNCH_DIR/navigate_through_poses_w_replanning_and_recovery.xml:/config/navigate_through_poses_w_replanning_and_recovery.xml:ro" \
  --volume "$SCRIPT_DIR/wait_nav2_active.py:/config/wait_nav2_active.py:ro" \
  --volume "$SCRIPT_DIR/cmd_vel_relay.py:/config/cmd_vel_relay.py:ro" \
  --volume "$SCRIPT_DIR/velocity_safety.py:/config/velocity_safety.py:ro" \
  --volume "$SCRIPT_DIR/sensor_freshness.py:/config/sensor_freshness.py:ro" \
  --volume "$SCRIPT_DIR/benchmark_nav2_goal.py:/config/benchmark_nav2_goal.py:ro" \
  --volume "$SCRIPT_DIR/bringup_nav2.py:/config/bringup_nav2.py:ro" \
  --volume "$SCRIPT_DIR/nav2_healthcheck.py:/config/nav2_healthcheck.py:ro" \
  --volume "$SCRIPT_DIR/verify_tf_chain.py:/config/verify_tf_chain.py:ro" \
  --volume "$SCRIPT_DIR/nav2_obstacle_course.py:/config/nav2_obstacle_course.py:ro" \
  --volume "$SCRIPT_DIR/route_frames.py:/config/route_frames.py:ro" \
  --volume "$SCRIPT_DIR/frontier_explorer.py:/config/frontier_explorer.py:ro" \
  --volume "$SCRIPT_DIR/frontier_geometry.py:/config/frontier_geometry.py:ro" \
  --volume "$SCRIPT_DIR/tf_edge_snapshot.py:/config/tf_edge_snapshot.py:ro" \
  --volume "$SCRIPT_DIR/preflight_nav2.py:/config/preflight_nav2.py:ro" \
  --volume "$MAP_DIR:/maps" \
  --entrypoint bash \
  husarion/navigation2:humble \
  -lc 'source /opt/ros/humble/setup.bash && exec ros2 launch /config/nav2_with_robot.launch.py params_file:=/config/nav2_params.yaml use_sim_time:=true autostart:=false' >/dev/null

echo "Activating Nav2 lifecycle nodes in a deterministic order..."
if ! docker exec robofix-nav2 bash -lc 'source /opt/ros/humble/setup.bash && python3 /config/bringup_nav2.py --timeout 90'; then
  echo "ERROR: Explicit Nav2 lifecycle bring-up failed. Recent logs:" >&2
  docker logs --tail 180 robofix-nav2 >&2 || true
  exit 1
fi

if ! docker exec robofix-nav2 bash -lc 'source /opt/ros/humble/setup.bash && python3 /config/wait_nav2_active.py --timeout 90'; then
  echo "ERROR: Nav2 did not activate every lifecycle node. Recent logs:" >&2
  docker logs --tail 180 robofix-nav2 >&2 || true
  exit 1
fi

echo
echo "LiDAR self-filter, SLAM Toolbox and Nav2 are running."
echo "No navigation goal has been sent by this script."
echo "Run deployment/physical_ai/scripts/verify_autonomy.sh to inspect live topics and lifecycle states."
