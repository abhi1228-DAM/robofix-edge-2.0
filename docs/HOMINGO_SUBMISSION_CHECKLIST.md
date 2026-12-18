# Homingo Hack Days 2026 — RoboFix Edge 2.0 submission checklist

**Submission window:** 4–6 December 2026; closes 6 December 2026 at 11:59 PM IST.
**Official requirements:** public GitHub repository with README/setup steps, a short demo video showing the project working, and a short pitch deck. A deployed link is optional. AI tools are allowed and must be disclosed in the README.

## Submission assets

- Project: RoboFix Edge 2.0 — AI-assisted robotics diagnostics and simulation-only navigation monitoring.
- Track: Agents (use the track already selected in the participant dashboard).
- Public repository: https://github.com/abhi1228-DAM/robofix-edge-2.0
- Current working branch: https://github.com/abhi1228-DAM/robofix-edge-2.0/tree/feature/physical-ai-integration
- Public demo video link: https://drive.google.com/file/d/1opAtQP-sXVWfhfqBv4QZ3DPltdZgkDo5/view?usp=share_link (verified in a logged-out browser; playback offered; displayed file: Screen Recording 2026-12-04 at 9.40.40 pm.mov).
- Narrated demo source: [media/robofix-edge-2-voiceover-demo-2026-12-04.mp4](../media/robofix-edge-2-voiceover-demo-2026-12-04.mp4)
- Updated 10-slide pitch deck: [presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx](../presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx)
- Public pitch deck file: https://github.com/abhi1228-DAM/robofix-edge-2.0/blob/main/presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx
- Supplemental current-session dashboard recording: [media/robofix-edge-2-live-dashboard-demo-2026-12-04.mp4](../media/robofix-edge-2-live-dashboard-demo-2026-12-04.mp4)
- Updated dashboard visual: [robofix-visual-upgrade-dashboard-2026-12-04.png](images/robofix-visual-upgrade-dashboard-2026-12-04.png)
- Updated Gazebo visual: [robofix-gazebo-visual-upgrade-2026-12-04.png](images/robofix-gazebo-visual-upgrade-2026-12-04.png)
- Visual-upgrade verification: [VISUAL_ENVIRONMENT_UPGRADE_2026-12-04.md](VISUAL_ENVIRONMENT_UPGRADE_2026-12-04.md)
- Latest submission evidence: [HOMINGO_LATEST_SUBMISSION_EVIDENCE_2026-12-04.md](HOMINGO_LATEST_SUBMISSION_EVIDENCE_2026-12-04.md)
- Local dashboard: http://127.0.0.1:8765 (not a public website).

## Before submitting

- [ ] Confirm the participant dashboard shows the correct project, solo entry and Agents track.
- [ ] Parent/legal guardian provides verifiable consent before participation/submission; do not mark this complete without confirmation.
- [ ] Open the public repository in a logged-out browser and confirm that all submitted files are accessible.
- [ ] Play the narrated MP4 from start to finish and check audio/video sync. It is an earlier 4 December capture; its spoken metrics (75.6%, four goals, 105 tests) are historical. The updated deck reports the later 55.5% estimate, two attempted goals, zero verified arrivals and 143 tracked tests on the judges-feedback branch.
- [ ] Open the updated PPTX and check all slides, images, labels and source notes.
- [ ] Upload/link the MP4 and PPTX using the exact submission fields specified by the organisers.
- [ ] Test the uploaded video and presentation links from a logged-out browser.
- [ ] Do not submit the older 20.47-second dashboard-preview clips as the current-build demonstration.
- [ ] Confirm no secrets, local environments, caches or development backups are committed.
- [ ] Reopen the Homingo dashboard and verify the repository, video and presentation links were saved.

## Evidence-supported project claims

- One blue differential-drive robot in the checked-in Gazebo simulation.
- ROS 2 node/topic/service discovery and expected-resource checks.
- Live odometry and 360-sample Gazebo LaserScan integration.
- SLAM Toolbox map publisher and saved **partial** occupancy grids.
- Seven Nav2 lifecycle nodes active in the verified runtime session.
- Global and local costmap topics and navigation action servers available.
- Guarded velocity relay and operator stop path.
- Latest supervised frontier attempt: **55.5% estimated coverage; two goals attempted; zero verified arrivals; stopped on the footprint inflation-band check.** The earlier 75.6% estimate and four-goal attempt are historical and are labelled as such in the updated deck.
- Latest judges-feedback branch regression suite: **143 passed, 0 failed** (Python-only; simulation runtime still requires a Docker/Gazebo run).
- Final stopped footprint preflight: **2 cells at inflation cost 99; 0 hard-lethal cells at cost 100; 0.000 m/s**.
- Local Ollama explanation, evidence-based Incident Center and human review.

## Do not claim

- Full-arena mapping or verified exploration completion.
- Reliable long-route navigation or robust multi-obstacle navigation.
- A completed recovery-behavior benchmark.
- A trained adaptive controller or human-like robot learning.
- Autonomous robot repair.
- Physical robot validation or hardware safety.

## AI and development-tools disclosure

The README discloses ChatGPT as development assistance and Ollama with Qwen2.5:3B as the local application inference model. The demo voice-over is computer-generated English narration. Ensure the disclosure matches every tool/model actually used by the participant; be prepared to explain the architecture, implementation choices, regression tests and known limitations.

## Build-window and originality evidence

The available Git history begins with the initial RoboFix diagnostic-interface commit on 21 November 2026 at 15:18 in the Mac's recorded UTC−06 timezone (22 November 2026, 02:48 IST), after the official 21 November build-phase start. This supports the build-window timeline for this repository, but does not independently establish whether any uncommitted prototype or earlier work existed elsewhere. Do not submit any pre-kick-off work if it falls under the organiser's originality restriction.

## Final responsibility

The repository contains the prepared submission assets, but the participant must still upload the files and complete the Homingo dashboard submission. Reopen the dashboard to verify that each upload/link was saved before the deadline.


## Post-review AI output validation

- Qwen 2.5 3B was evaluated on seven fixed synthetic explanation cases on 18 December 2026: **6/7 rubric checks passed (85.7%)**.
- The remaining failure was a contradictory overall status (NORMAL) despite a per-topic HIGH odometry result. It is recorded in reports/qwen-explanation-evaluation-2026-12-18.json.
- The application now applies deterministic guardrails before displaying resource, telemetry and log explanations. The model output remains advisory; deterministic findings are authoritative.
- This small synthetic rubric result is not general diagnostic accuracy, unseen-fault performance or physical-robot validation.


## New runtime validation — 18 December 2026

- Reproducible ARM64 ROS 2 Humble / Gazebo Fortress container built and started.
- Pinned AutoFleet package compiled; single-robot Gazebo bridge, LiDAR self-filter, SLAM Toolbox and all seven Nav2 lifecycle nodes became active.
- Read-only verification passed the live TF chain, map publication, sensor topics and stationary full-footprint preflight.
- Five short straight-line 0.20 m Nav2 simulation goals achieved **5/5 verified arrivals**; median final position error **0.0988 m** and median elapsed time **2.062 s**.
- Live operator-stop relay check reported BLOCKED on stop and IDLE after clearing.
- Raw evidence: reports/nav2-goal-trials-2026-12-18.csv; summary: reports/nav2-goal-evaluation-2026-12-18.json.
- Scope limitation: this is not a frontier-exploration or obstacle-course benchmark and is not a physical-robot safety claim. Keep the earlier 55.5% / zero frontier-arrival result as a separate historical exploration result.
