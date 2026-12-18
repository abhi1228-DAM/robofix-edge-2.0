#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER="robofix-nav2"
TRIALS="${1:-5}"
DISTANCE_M="0.20"
TIMEOUT_S="25"
STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
CSV_NAME="nav2_goal_trials_eval_${STAMP}.csv"
CSV_CONTAINER="/maps/${CSV_NAME}"
CSV_HOST="$ROOT/data/maps/${CSV_NAME}"

case "$TRIALS" in
  ''|*[!0-9]*)
    echo "Usage: $0 [trial-count 1..10]" >&2
    exit 2
    ;;
esac
if (( TRIALS < 1 || TRIALS > 10 )); then
  echo "Trial count must be between 1 and 10." >&2
  exit 2
fi

command -v docker >/dev/null 2>&1 || {
  echo "Docker CLI is required." >&2
  exit 1
}
if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null || true)" != "true" ]]; then
  echo "The Nav2 sidecar '$CONTAINER' is not running. No goal was sent." >&2
  exit 1
fi

mkdir -p "$ROOT/data/maps"
echo "Running up to $TRIALS short, 0.20 m Nav2 goals in Gazebo simulation only."
echo "Trials stop at the first unverified arrival or safety gate failure."
echo "CSV: $CSV_HOST"

for ((trial=1; trial<=TRIALS; trial++)); do
  echo
  echo "=== Simulation trial $trial / $TRIALS ==="
  if ! docker exec "$CONTAINER" bash -lc \
    "source /opt/ros/humble/setup.bash && python3 /config/benchmark_nav2_goal.py --distance $DISTANCE_M --timeout $TIMEOUT_S --csv $CSV_CONTAINER"; then
    echo "Trial $trial was not verified. Stopping further goal submissions."
    break
  fi
done

if [[ ! -s "$CSV_HOST" ]]; then
  echo "No trial CSV was written. No navigation result can be reported." >&2
  exit 1
fi

echo
python3 "$ROOT/scripts/summarize_nav2_trials.py" "$CSV_HOST"
