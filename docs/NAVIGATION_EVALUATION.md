# Simulation navigation evaluation

The navigation benchmark uses the Nav2 \`NavigateToPose\` action in Gazebo.
It sends a short 0.20 m forward goal only after preflight verifies:

- Current local costmap, odometry and filtered LiDAR messages are fresh.
- The robot starts stationary.
- The full robot footprint is clear and contains no unknown cells.
- The map-to-drive-axle transform and Nav2 action server are available.

During a goal, it cancels on stale sensors, a blocked/unknown footprint,
excessive displacement, excessive heading deviation, or timeout. The velocity
relay independently enforces the same fail-closed sensor/footprint policy.

A goal is counted as **verified** only when:
- Nav2 reports action status SUCCEEDED.
- Final TF position error is within the live Nav2 XY goal tolerance.
- Fresh final odometry reports the robot stationary.
- The final footprint check passes and the required sensor streams remain fresh.

## Run a bounded evaluation

Start Docker and use the reproducible setup first. Then run:

    ./scripts/run_nav2_evaluation.sh 5

The runner accepts 1–10 trials and stops submitting goals at the first unverified
trial. Results are saved under \`data/maps/nav2_goal_trials_eval_*.csv\`.

The summarizer reports attempts, Nav2 action successes, verified arrivals,
verified success rate, median verified position error and median verified time.

Do not report an action status alone as proof of arrival. Do not run this benchmark
on physical hardware.


## Recorded simulation run — 18 December 2026

The reproducible environment was started on an Apple Silicon Mac. The pinned
AutoFleet navigation package compiled successfully, and the single-robot
Gazebo world, bridge, LiDAR self-filter, SLAM Toolbox and all seven Nav2
lifecycle nodes became active. Read-only verification also passed the
map/odom/drive-axle/chassis/LiDAR TF chain and the stationary full-footprint
preflight.

Five consecutive 0.20 m straight-line Nav2 goals were evaluated:

| Metric | Result |
|---|---:|
| Attempts | 5 |
| Nav2 action successes | 5 |
| Verified goal arrivals | 5 |
| Verified success rate | 100% |
| Median final position error | 0.0988 m |
| Median elapsed time | 2.062 s |
| Stationary final odometry | 5/5 |
| Clear final footprint | 5/5 |

Every result was counted as verified only after the action succeeded, final
position error met the active 0.12 m Nav2 tolerance, final sensor streams were
fresh, the current footprint was clear, and odometry confirmed that the robot
had stopped.

Evidence files:
- reports/nav2-goal-trials-2026-12-18.csv — raw per-trial measurements.
- reports/nav2-goal-evaluation-2026-12-18.json — summary and evaluation scope.

The operator-stop relay was also exercised without sending a movement goal:
the relay reported BLOCKED: operator stop is active, then
IDLE: operator stop cleared; safety gates still apply.

These results apply only to five short, straight-line goals in Gazebo. They do
not demonstrate long-range navigation, frontier-exploration coverage,
obstacle-course performance, or physical-robot safety.
