# Reproducible RoboFix simulation environment

RoboFix is a simulation-first research prototype. This setup creates the
ROS 2 Humble + Gazebo Fortress environment and obtains the exact AutoFleet
navigation dependency used for the SDF-derived chassis and drive-axle TF frames.

## Requirements

- macOS or Linux with Docker Desktop / Docker Engine and Docker Compose v2.
- Git.
- Internet access for the base image, OS packages and pinned source dependency.
- Enough free disk space for the ROS/Gazebo image and build layers.

## One-command bootstrap

From the repository root:

    ./scripts/bootstrap_simulation.sh

The script:
1. Checks Docker and Compose availability.
2. Retrieves AutoFleet-Edge at commit
   \`0637d56029a7e1c0c3bacf493c0c27018eff32c5\`.
3. Applies the checked-in RoboFix TF / Nav2 integration patch to a cache copy.
4. Builds the \`autofleet-desktop\` image from \`Dockerfile.simulation\`.
5. Creates the named container with \`compose.simulation.yaml\`.
6. Builds the AutoFleet ROS package and starts the single-robot Gazebo world.

The pinned external checkout is stored under
\`~/.cache/robofix-edge/\`; it does not modify a separately cloned AutoFleet repo.

## Start and verify autonomy

After bootstrap:

    ./deployment/physical_ai/scripts/start_autonomy.sh
    ./deployment/physical_ai/scripts/verify_autonomy.sh

These commands start SLAM Toolbox and Nav2 and verify the required ROS graph,
fresh clock/odometry/LiDAR, TF chain, lifecycle nodes, costmaps and guarded relay.
Startup does not send a navigation goal.

Open the VNC desktop at:

    http://localhost:6080

## Stop the environment

    docker compose -f compose.simulation.yaml down

The source repositories and cached dependency remain unchanged.

## Important scope

- The simulator is not a physical-robot controller.
- Do not connect this velocity relay to physical hardware.
- The relay blocks non-zero motion unless its local costmap, odometry and filtered
  LiDAR are fresh, the full current footprint is clear, and no operator stop is active.
- Docker/Gazebo runtime verification must be run on a machine with Docker available.
