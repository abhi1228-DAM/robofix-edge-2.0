# RoboFix Edge 2.0 - latest Homingo submission evidence

**Project:** RoboFix Edge 2.0
**Track:** Agents
**Repository:** https://github.com/abhi1228-DAM/robofix-edge-2.0
**Latest evidence snapshot:** 4 December 2026, later supervised session

## Current verified project state

- Public GitHub repository confirmed through the GitHub API; anonymous HTTP requests to the repository's current MP4 and PPTX assets returned HTTP 200.
- Docker Desktop 4.96.3 and Docker Engine 29.9.2 are running. The installed app is under /Applications/Docker.app; /usr/local/bin/docker points to the installed CLI, not the mounted installer volume.
- autofleet-desktop, robofix-slam, and robofix-nav2 containers are running.
- The ROS-Gazebo bridge exposes the blue robot's command, odometry and LiDAR topics plus /clock.
- SLAM Toolbox publishes /map.
- All seven Nav2 lifecycle nodes were verified active after the restart.
- Fresh regression-suite recheck on 5 December 2026: **119 passed, 0 failed** (PYTHONPATH=. .venv/bin/python -m pytest -q tests --import-mode=importlib; 0.33 seconds).

## Latest supervised exploration attempt

- Estimated map coverage at the final stop: **55.5%**.
- Frontier goals attempted: **2**.
- Verified goal arrivals: **0**.
- The first goal was aborted; the built-in collision-aware backup completed.
- On the second goal, the explorer detected that the actual robot footprint intersected the inflated costmap safety band and stopped the run.
- Post-stop odometry: **0.000 m/s** linear and angular velocity.
- Post-stop local costmap: **2 cells at cost 99 inside the footprint; 0 hard-lethal cells at cost 100**.
- The robot remained stationary. No collision checking or costmap safety threshold was disabled.

This result demonstrates a working supervised exploration pipeline and safety stop, not successful full-arena exploration. Do not claim full mapping, successful autonomous navigation or completed exploration.

## Demo video and deck relationship

The existing 96-second narrated MP4 is an earlier 4 December capture. Its spoken metrics (75.6% earlier map estimate, four earlier goal attempts and 105 tests) refer to that earlier snapshot. The updated submission deck explicitly labels the 75.6% map as historical and reports the later run: 55.5% estimate, two attempts, zero verified arrivals. The regression suite was rerun on 5 December 2026 with 119 passing tests.

The earlier dashboard screenshot used in the updated deck is labelled as a capture from a healthy runtime on 4 December. A subsequent browser check after the later Docker recovery returned HTTP 200 but showed stale odometry in the dashboard UI; that later screenshot is not presented as live telemetry evidence.

## Submission assets

- Narrated demo MP4: media/robofix-edge-2-voiceover-demo-2026-12-04.mp4
- Updated 10-slide PowerPoint: presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx
- Updated visual evidence: docs/images/robofix-visual-upgrade-dashboard-2026-12-04.png and docs/images/robofix-gazebo-visual-upgrade-2026-12-04.png

## Claims to avoid

- Full-arena mapping or full autonomous exploration.
- Reliable long-route or multi-obstacle navigation.
- Physical robot validation or hardware safety.
- Autonomous repair or human-like learning.


## Post-review test-count correction — 18 December 2026

The 5 December local test command reported 119 passing tests because the local
working copy also contained seven untracked Olostep research tests. Those seven
tests were not part of the public repository branch. A clean public checkout
therefore exposed 112 tracked tests, matching the judge's collection count.

The separate judges-feedback/fixes branch adds tracked freshness, relay,
diagnostic-fixture and navigation-evaluation tests. Its current Python-only
suite contains **143 tracked tests**. These tests do not establish live Gazebo
or physical-robot performance. The Docker/Gazebo runtime changes require a
separate run with Docker Desktop available.


## New runtime validation — 18 December 2026

The new judges-feedback branch was run on the local ARM64 Mac with Docker
Desktop. The pinned AutoFleet-Edge navigation package compiled, the single
Gazebo robot and ROS-Gazebo bridge started, and LiDAR self-filter, SLAM Toolbox,
the live map snapshot monitor and all seven Nav2 lifecycle nodes became active.
The read-only verification passed the live TF chain, map/sensor topics and
stationary footprint preflight.

A separate bounded Nav2 benchmark ran five 0.20 m straight-line simulation
goals. All five were independently verified by action result, final
position tolerance, fresh sensor data, clear footprint and stationary final
odometry: **5/5 verified arrivals (100%)**. Median final position error was
0.0988 m and median elapsed time was 2.062 s. The operator-stop relay also
reported BLOCKED when asserted and IDLE after it was cleared.

Raw trial evidence is reports/nav2-goal-trials-2026-12-18.csv, with the
summary in reports/nav2-goal-evaluation-2026-12-18.json.

This is a short straight-line simulation benchmark. It does not replace the
earlier frontier-exploration result (55.5% estimated coverage and zero
verified frontier arrivals), and it does not establish physical-robot safety.
