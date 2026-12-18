> **Post-review branch status (18 December 2026):** the current judges-feedback branch has 143 tracked Python tests. The older 4 December demo remains historical and does not show the new sensor-freshness gates, relay audit status or verified-goal benchmark. Do not imply those changes were present in that recording.

> **Snapshot note:** The existing MP4 is an earlier 4 December narrated capture. Its spoken 75.6% map estimate, four attempted goals and 105-test count belong to that earlier snapshot. The later supervised run reached 55.5% estimated coverage, attempted two goals with zero verified arrivals, and the tracked suite has 112 passing tests. The final footprint check found two cost-99 inflation-band cells, zero cost-100 hard-lethal cells, and zero measured velocity after the stop. Use the updated submission deck and latest evidence report for current figures.

# RoboFix Edge 2.0 — narrated Homingo demo

**Runtime:** approximately 96 seconds
**Video:** `media/robofix-edge-2-voiceover-demo-2026-12-04.mp4`
**Presentation:** `presentations/Robofix-Edge-2-Homing-2026-12-04.pptx`
**Narration:** computer-generated English voice-over (Samantha), not a recording of the participant's own voice.

## Scene and narration script

| Scene | Approx. time | On-screen visual |
|---|---:|---|
| 1. Introduction | 0–8 s | RoboFix project cover and live dashboard |
| 2. Problem | 8–16 s | Evidence categories |
| 3. Architecture | 16–27 s | Gazebo → ROS 2 → SLAM/Nav2 → dashboard |
| 4. Live dashboard | 27–40 s | Fresh live Streamlit dashboard capture |
| 5. SLAM map | 40–51 s | Latest saved partial occupancy grid |
| 6. Nav2 readiness | 51–62 s | Lifecycle readiness and exploration outcome |
| 7. Frontier update | 62–72 s | Boundary-aware frontier detection and tests |
| 8. Incident Center | 72–79 s | Local AI and human-review workflow |
| 9. Results and limitations | 79–88 s | Partial coverage and incomplete run |
| 10. Next steps | 88–96 s | Repeatable exploration roadmap |

### Exact voice-over

**1 — Introduction**

“Hello. RoboFix Edge 2.0 is a human-supervised robotics diagnostics and simulation-navigation platform.”

**2 — Problem**

“Robot debugging splits across ROS graphs, sensor streams, maps and logs. RoboFix brings that evidence into one local workflow.”

**3 — Architecture**

“Gazebo simulates one blue robot. ROS 2 carries LiDAR, odometry and TF. SLAM Toolbox maps; Nav2 plans; the dashboard presents the evidence.”

**4 — Live dashboard**

“This is the actual running dashboard. The captured scan had 360 samples, 299 valid returns, a 1.38 metre nearest return and 2.69 metre front clearance.”

**5 — SLAM mapping**

“The latest saved map is 279 by 240 cells at five-centimetre resolution. Its last arena-coverage estimate was 75.6 percent; it is partial.”

**6 — Nav2 and safety**

“All seven Nav2 lifecycle nodes were active. Preflight found zero hard-lethal cells inside the stationary footprint. Four frontier goals were attempted, with zero verified arrivals.”

**7 — Frontier algorithm update**

“We added boundary-aware frontier detection and grid-index safeguards. The full regression suite now passes 105 tests. Collision checks remain enabled.”

**8 — Incident Center**

“Local Ollama explains supplied evidence and possible causes. It does not repair the robot or replace operator decisions.”

**9 — Outcome**

“This exploration run did not finish the arena. The operator stop was acknowledged and measured velocity returned to zero. No physical robot was tested.”

**10 — Next steps**

“Next, we will diagnose Nav2 aborts, improve accessible frontier choices and repeat controlled mapping trials. Thank you.”

## Recording and submission notes

- Dashboard imagery is a fresh capture of the running local Streamlit application on 4 December 2026.
- The map image is the actual latest saved SLAM Toolbox export.
- The video uses a computer-generated English voice-over.
- The narration explicitly discloses the incomplete result: the last coverage estimate was 75.6%, four navigation goals were attempted, and none achieved verified arrival.
- The robot was stopped by the operator; the stop was acknowledged and measured velocity returned to zero.
- Results are from simulation only. No physical robot or hardware safety validation is claimed.
- Upload the MP4 and PowerPoint to the exact Homingo submission fields and verify both links from a logged-out browser.


## 18 December Nav2 waypoint validation

The updated judges-feedback branch has a separate five-trial short straight-line
Nav2 simulation result: five out of five verified waypoint arrivals, with
fresh sensor data, clear final footprint and stationary final odometry. This
does not change the historical 55.5% frontier-exploration result or the older
recording; those are different experiments. Use the raw trial CSV and JSON
summary in reports/ when presenting the newer result.
