#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_FILE="$ROOT/compose.simulation.yaml"
COMPOSE_PROJECT="robofix-ai"
SIM_CONTAINER="autofleet-desktop"
AUTOFLEET_REPO="https://github.com/abhi1228-DAM/autofleet-edge.git"
AUTOFLEET_BRANCH="feature/physical-ai-integration"
AUTOFLEET_REF="0637d56029a7e1c0c3bacf493c0c27018eff32c5"
CACHE_ROOT="${XDG_CACHE_HOME:-$HOME/.cache}/robofix-edge"
AUTOFLEET_CACHE="$CACHE_ROOT/autofleet-edge-$AUTOFLEET_REF"
AUTOFLEET_PACKAGE="$AUTOFLEET_CACHE/ros2_ws/src/autofleet_navigation"
PATCH_FILE="$ROOT/simulation/autofleet_navigation_physical_ai.patch"
PATCH_MARKER="$AUTOFLEET_CACHE/.robofix-physical-ai-patch-applied"

command -v docker >/dev/null 2>&1 || {
  echo "ERROR: Docker CLI is required." >&2
  exit 1
}
docker info >/dev/null 2>&1 || {
  echo "ERROR: Docker Desktop is not running. Start Docker Desktop, then rerun this script." >&2
  exit 1
}
docker compose version >/dev/null 2>&1 || {
  echo "ERROR: Docker Compose v2 is required." >&2
  exit 1
}
command -v git >/dev/null 2>&1 || {
  echo "ERROR: Git is required to retrieve the pinned AutoFleet dependency." >&2
  exit 1
}

mkdir -p "$CACHE_ROOT"
if [[ ! -d "$AUTOFLEET_CACHE/.git" ]]; then
  echo "Cloning pinned AutoFleet-Edge revision $AUTOFLEET_REF..."
  git clone --filter=blob:none --no-checkout --single-branch \
    --branch "$AUTOFLEET_BRANCH" "$AUTOFLEET_REPO" "$AUTOFLEET_CACHE"
  git -C "$AUTOFLEET_CACHE" checkout --detach "$AUTOFLEET_REF"
fi

actual_ref="$(git -C "$AUTOFLEET_CACHE" rev-parse HEAD)"
if [[ "$actual_ref" != "$AUTOFLEET_REF" ]]; then
  echo "ERROR: AutoFleet dependency revision mismatch: expected $AUTOFLEET_REF, got $actual_ref" >&2
  exit 1
fi

if [[ ! -f "$PATCH_MARKER" ]]; then
  if git -C "$AUTOFLEET_CACHE" apply --check "$PATCH_FILE"; then
    git -C "$AUTOFLEET_CACHE" apply "$PATCH_FILE"
  elif git -C "$AUTOFLEET_CACHE" apply --reverse --check "$PATCH_FILE"; then
    echo "RoboFix integration patch is already applied in the pinned cache."
  else
    echo "ERROR: The AutoFleet cache is neither clean nor patched as expected." >&2
    echo "Remove only this pinned cache directory and rerun bootstrap: $AUTOFLEET_CACHE" >&2
    exit 1
  fi
  touch "$PATCH_MARKER"
fi

test -f "$AUTOFLEET_PACKAGE/package.xml" || {
  echo "ERROR: Pinned autofleet_navigation package is incomplete." >&2
  exit 1
}

# Preserve an old manually-created container that happens to use the same name.
# Never stop or delete a running foreign container automatically.
if docker inspect "$SIM_CONTAINER" >/dev/null 2>&1; then
  existing_project="$(docker inspect -f '{{index .Config.Labels "com.docker.compose.project"}}' "$SIM_CONTAINER" 2>/dev/null || true)"
  existing_state="$(docker inspect -f '{{.State.Status}}' "$SIM_CONTAINER" 2>/dev/null || true)"
  if [[ "$existing_project" != "$COMPOSE_PROJECT" ]]; then
    if [[ "$existing_state" == "running" ]]; then
      echo "ERROR: A running container named '$SIM_CONTAINER' belongs to another setup (project: ${existing_project:-unmanaged})." >&2
      echo "Stop and rename that container manually after checking its data; bootstrap will not interrupt it." >&2
      exit 1
    fi
    legacy_name="${SIM_CONTAINER}-legacy-$(date -u +%Y%m%dT%H%M%SZ)"
    echo "Preserving the stopped foreign container as '$legacy_name'..."
    docker rename "$SIM_CONTAINER" "$legacy_name"
  fi
fi

echo "Building/starting the reproducible ROS 2 + Gazebo simulation container..."
docker compose -p "$COMPOSE_PROJECT" -f "$COMPOSE_FILE" up -d --build "$SIM_CONTAINER"

echo "Starting the single-robot Gazebo world and ROS-Gazebo bridge..."
AUTOFLEET_NAVIGATION_PACKAGE="$AUTOFLEET_PACKAGE" \
  bash "$ROOT/simulation/start_single_robot.sh"

echo
echo "Simulation container: autofleet-desktop"
echo "VNC desktop: http://localhost:6080"
echo "AutoFleet dependency: $AUTOFLEET_REF (with the RoboFix SDF-frame patch)"
echo "Bootstrap sends no navigation goal and performs no movement command."
