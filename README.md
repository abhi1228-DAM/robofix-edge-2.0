# RoboFix Edge 2.0

**RoboFix AI — human-supervised robotics diagnostics and simulation-first navigation research.**

Built for **Homingo Hack Days 2026 · Agents track**. The project is framed around **A1 — Software built for agents**: structured, evidence-grounded tools for inspecting a ROS 2 robotics system, with a local language model explaining the findings and a human operator retaining control.

> **Scope:** simulation-only research prototype. RoboFix does not autonomously repair a robot, issue unsupervised repair commands, or claim physical-robot validation.

**Canonical repository:** https://github.com/abhi1228-DAM/robofix-edge-2.0
**Legacy URL:** https://github.com/abhi1228-DAM/robofix-ai (redirects to this repository)

![Python](https://img.shields.io/badge/Python-3.x-blue)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Gazebo](https://img.shields.io/badge/Simulation-Gazebo%20Fortress-4B6EAF)
![Dashboard](https://img.shields.io/badge/Dashboard-Streamlit-FF4B4B)
![Local AI](https://img.shields.io/badge/Local%20AI-Ollama%20%7C%20Qwen2.5%3A3B-444444)
![Tests](https://img.shields.io/badge/Regression%20tests-143%20passed-success)

## Project visuals

The screenshots below are stored in this repository under `docs/images/`.

<p align="center">
  <img src="https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-edge-2-cover.jpg" alt="RoboFix Edge 2.0 project cover" width="900">
</p>

<p align="center">
  <img src="https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-edge-2-dashboard-preview.jpg" alt="RoboFix Edge 2.0 dashboard preview" width="900">
</p>

| Gazebo simulation | Live diagnostics |
|---|---|
| ![Gazebo simulation environment](https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-gazebo-visual-upgrade-2026-12-04.png) | ![RoboFix live dashboard](https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-live-dashboard-hero-2026-12-04.png) |

| SLAM map | Navigation evidence |
|---|---|
| ![SLAM occupancy map](https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-slam-map.png) | ![Supervised navigation trials](https://raw.githubusercontent.com/abhi1228-DAM/robofix-edge-2.0/main/docs/images/robofix-edge-2-nav2-trials.jpg) |

## Homingo submission links

- **Primary short demo recording (Google Drive):** https://drive.google.com/file/d/1opAtQP-sXVWfhfqBv4QZ3DPltdZgkDo5/view?usp=share_link
- **LinkedIn project post:** https://lnkd.in/p/djr2E7E6
- **10-slide pitch deck:** [Open the public PowerPoint](presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx)
- **Narrated demo MP4 in this repository:** [Watch / download the 4 December recording](media/robofix-edge-2-voiceover-demo-2026-12-04.mp4)

**Demo context:** the 96-second narrated MP4 is a 4 December capture. Its spoken figures (75.6% earlier map estimate, four earlier goal attempts and 105 tests) are historical, not the latest result. The latest supervised exploration snapshot is 55.5% estimated coverage, two goals attempted and zero verified arrivals. The original 5 December count of 119 included seven locally present but untracked Olostep research tests; the public clean checkout therefore contained 112. The current judges-feedback branch has 143 tracked tests. The updated pitch deck and the current evidence below take precedence over the older narration. The primary Google Drive screen recording is a separate, shorter dashboard capture.


## Homingo judge-feedback improvements

The judges-feedback/fixes branch addresses the review findings:

- Each map, odometry and LiDAR stream now has an independent receive-age check. A fresh snapshot-file timestamp cannot make old sensor messages appear live.
- The Nav2 velocity relay fails closed unless the local costmap, odometry and filtered LiDAR are fresh, the current full robot footprint is clear, and no operator stop is active. Unknown costmap cells under the footprint are treated as blocked.
- The former direct cmd_vel diagnostic and waypoint paths are disabled. Simulation movement is routed through Nav2's action/controller path.
- A safety-state topic (/robofix/safety/status) records when commands are allowed or blocked.
- The AutoFleet navigation dependency is pinned to a specific commit and its RoboFix TF/footprint integration patch is checked in. The bootstrap script builds the named simulation container from the included Compose/Docker files.
- A labelled synthetic diagnostic fixture suite and confusion-matrix report are provided. These measure deterministic rule behaviour on the included fixtures only, not Qwen or real-world diagnostic accuracy.
- The Nav2 benchmark now counts a goal as verified only when the action succeeds, final pose error meets the live tolerance, sensors remain fresh, the footprint is clear, and odometry confirms a stop.

**Runtime validation (18 December 2026):** the ARM64 Docker image built successfully; the pinned AutoFleet package compiled; single-robot Gazebo, LiDAR self-filter, SLAM Toolbox and all seven Nav2 lifecycle nodes started. Read-only verification confirmed the TF chain, live odometry/LiDAR/clock, occupancy map and clear stationary footprint. Five short 0.20 m straight-line Nav2 goals then achieved **5/5 verified arrivals** (100%; median final position error 0.0988 m; median time 2.062 s). Each trial ended with fresh sensors, a clear footprint and stationary odometry. The operator-stop relay was also live-tested: it reported BLOCKED on stop and IDLE after clearing. These results are simulation-only and do not establish frontier-exploration or physical-robot performance.

## The problem

Robotics debugging is spread across ROS 2 nodes, topics, services, telemetry, simulator state, maps and log messages. Engineers must correlate those signals before they can decide what to inspect next.

RoboFix brings these observations into one local workflow. Deterministic Python tools collect and classify evidence; a locally hosted language model explains the supplied evidence; the operator reviews the findings and chooses what to do.

## Agent-oriented workflow

1. **Observe:** collect ROS 2 graph information, odometry/LiDAR telemetry, simulator state and available navigation/mapping status.
2. **Validate:** compare discovered resources with configured expectations and classify telemetry as NORMAL, LOW, HIGH or INCONCLUSIVE.
3. **Explain:** use Ollama with the qwen2.5:3b model to summarise supplied observations and distinguish confirmed facts from possible causes.
4. **Review:** show recommended read-only checks and a downloadable evidence report for a human operator.

The workflow uses real local diagnostic tools, but it is **human-supervised**. The language model does not autonomously execute repairs or control the robot.

## What it includes

### ROS 2 diagnostics and fault checks
- Discovers configured ROS 2 nodes, topics and services from the Docker-based ROS 2 Humble environment.
- Compares discovered resources with expected resources.
- Reports missing configured resources separately from physical hardware faults.
- Produces downloadable diagnostic evidence.

### Telemetry and performance analysis
- Measures odometry and LiDAR topic publication rates.
- Adjusts expected rates using the median Gazebo real-time factor.
- Classifies measurements as NORMAL, LOW, HIGH or INCONCLUSIVE.
- Keeps measured observations separate from potential explanations.

### Live simulation view
- Displays one blue robot in Gazebo Fortress.
- Uses ROS 2 odometry and TF for the browser-rendered digital twin.
- Visualises measured 360-sample LiDAR data; range returns are **not** semantic object detections.
- Labels unavailable or stale samples instead of presenting them as live.

### SLAM and Nav2 integration
- Runs SLAM Toolbox against the simulation LiDAR stream and displays the published occupancy grid.
- Integrates Nav2 lifecycle nodes, costmaps and navigation actions in the simulation.
- Includes guarded velocity relay and operator stop handling.
- Treats map completeness and navigation success as measured outcomes, not assumptions.

### Evidence-based Incident Center
- Combines diagnostics, telemetry and bounded sensor summaries.
- Uses local Qwen 2.5 3B inference to explain supplied evidence.
- Separates observations, possible causes and recommended checks.
- Applies deterministic output guardrails: conflicting telemetry status, omitted resource faults and unsupported log speculation are withheld or replaced by evidence-only findings.\n- Keeps the operator responsible for decisions.

### AutoFleet-Edge research bridge
A read-only bridge imports and summarises AutoFleet navigation experiment CSV records. It does not publish ROS messages or modify AutoFleet records.

## Latest verified evidence

**Regression suite rerun: 5 December 2026**

    PYTHONPATH=. .venv/bin/python -m pytest -q tests --import-mode=importlib

    143 passed in 0.28s

**Latest supervised exploration snapshot: 4 December 2026**

| Measurement | Observed result |
|---|---:|
| Estimated map coverage at stop | 55.5% |
| Frontier goals attempted | 2 |
| Verified goal arrivals | 0 |
| Nav2 lifecycle nodes active at preflight | 7 / 7 |
| Cells inside footprint at high-inflation cost 99 | 2 |
| Hard-lethal cells at cost 100 | 0 |
| Linear and angular velocity after stop | 0.000 m/s and 0.000 rad/s |

The run stopped when the footprint safety check detected two cost-99 inflation-band cells. The robot remained stationary. This demonstrates supervised monitoring and a safety stop; it does **not** demonstrate completed full-arena exploration or reliable autonomous navigation.

Short bounded pose trials and additional runtime checks are recorded in the project evidence files. They are simulation results only.

## Judge-feedback evaluation evidence

- **Python regression suite:** 143 passed, 0 failed on the judges-feedback branch (the separate untracked Olostep research test is excluded).
- **Deterministic diagnostic fixtures:** 10/10 labelled synthetic cases matched expected resource and telemetry outcomes. This is fixture consistency, not real-world diagnostic accuracy.
- **Qwen explanation rubric:** 6/7 synthetic cases passed with qwen2.5:3b. One overall-status contradiction is retained in the report; the application guard replaces contradictory output with deterministic findings.
- **Navigation evaluation:** five bounded 0.20 m Nav2 simulation goals achieved **5/5 verified arrivals**. See the raw CSV and summary JSON under reports/. This is a short straight-line test, not a full exploration or physical-robot result.

Reports: [diagnostic fixture evaluation](reports/diagnostic-fixture-evaluation-2026-12-18.json) · [Qwen explanation evaluation](reports/qwen-explanation-evaluation-2026-12-18.json).

## Architecture

Gazebo Fortress (one blue robot) supplies the simulated world. ROS 2 Humble carries odometry, TF and LiDAR. Deterministic diagnostics and telemetry tools feed the Streamlit dashboard. Ollama/Qwen explains the supplied evidence for human review. SLAM Toolbox publishes a partial occupancy map for the Nav2 simulation stack, whose output passes through a guarded velocity relay.

## Technology

| Layer | Technology |
|---|---|
| Language | Python |
| Dashboard | Streamlit |
| Robotics middleware | ROS 2 Humble |
| Simulator | Gazebo Fortress |
| Mapping | SLAM Toolbox |
| Navigation | Nav2 |
| Container runtime | Docker Desktop |
| Local inference | Ollama + Qwen 2.5 3B |
| Tests | pytest |

## Run locally

### Requirements
- Apple Silicon or another compatible machine with Docker Desktop.
- Python 3.
- ROS 2 Humble simulation container.
- Ollama with qwen2.5:3b.
- The companion AutoFleet-Edge repository for the optional read-only experiment bridge.

### 1. Start the simulator

From the repository root:

    ./simulation/start_single_robot.sh

### 2. Start SLAM Toolbox and Nav2

    ./deployment/physical_ai/scripts/start_autonomy.sh
    ./deployment/physical_ai/scripts/verify_autonomy.sh

The startup scripts bring up the simulation stack and check readiness. They do not send a navigation goal.

### 3. Start the local model

    ollama pull qwen2.5:3b

Make sure the local Ollama service is running.

### 4. Start the dashboard

    source .venv/bin/activate
    python -m streamlit run app.py --server.address 127.0.0.1 --server.port 8765

Open http://127.0.0.1:8765 on the same machine. This is a local dashboard, not a public deployment.

### 5. Run the tests

    PYTHONPATH=. .venv/bin/python -m pytest -q tests --import-mode=importlib

The original 5 December 2026 local run reported 119 tests, but that count included seven untracked Olostep research tests; the clean public checkout contained 112. The current judges-feedback branch contains **143 tracked tests, 0 failed**. Regression tests validate selected software paths; they do not prove full autonomy or physical robot health.

## Limitations and responsible use

- Simulation-only prototype; no physical robot has been tested.
- The earlier supervised frontier-exploration run remains a separate historical result: 55.5% estimated coverage, two frontier goals attempted and zero verified frontier arrivals. A later, separate short straight-line Nav2 benchmark achieved 5/5 verified waypoint arrivals; these two metrics must not be conflated.
- Long-route and multi-obstacle navigation are not established as reliable.
- The saved occupancy maps are partial, not complete arena maps.
- AI explanations are advisory and may be wrong; possible causes are not confirmed root causes.
- The command-validation component is preliminary and is not a complete security boundary.
- RoboFix does not autonomously execute AI-generated repair commands or claim autonomous robot repair.
- No trained adaptive controller or human-like robot learning is claimed.
- The velocity relay is not a physical-hardware safety certification.

## Project evidence and documentation

- [Latest Homingo submission evidence](docs/HOMINGO_LATEST_SUBMISSION_EVIDENCE_2026-12-04.md)
- [Homingo submission checklist](docs/HOMINGO_SUBMISSION_CHECKLIST.md)
- [Narrated demo script and scene timings](docs/HOMINGO_DEMO_SCRIPT.md)
- [Physical AI integration verification](docs/PHYSICAL_AI_VERIFICATION_2026-12-04.md)
- [Dashboard renderer stability report](docs/DASHBOARD_RENDERER_FIX_2026-12-04.md)
- [Industrial visual environment report](docs/VISUAL_ENVIRONMENT_UPGRADE_2026-12-04.md)
- [Latest supervised exploration run](docs/AUTONOMOUS_EXPLORATION_RUN_2026-12-04.md)
- [Updated 10-slide pitch deck](presentations/RoboFix-Edge-2-Homing-Submission-Updated.pptx)

## AI tools and models disclosed

- **Development assistance:** ChatGPT was used for planning, debugging assistance, code-review support and documentation during the build.
- **Application-side inference:** Ollama serving the local qwen2.5:3b model explains supplied diagnostic evidence.
- The narrated demo uses computer-generated English voice-over.
- Open-source libraries, APIs and pre-trained models used by the project are identified in the source, dependency files and project documentation. The participant is responsible for understanding and explaining the submitted implementation.

## Author

**Abhilash B**
B.Tech Artificial Intelligence and Robotics · Dayananda Sagar University, Bengaluru

- GitHub: https://github.com/abhi1228-DAM
- LinkedIn: https://www.linkedin.com/in/abhi1228-dam/
