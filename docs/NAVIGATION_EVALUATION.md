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
