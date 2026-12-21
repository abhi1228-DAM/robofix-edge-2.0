# Warehouse V2: reproducible startup and presentation

This feature branch preserves `simulation/robofix_single_robot.sdf` and the existing Warehouse V2 SDF. The vehicle's model, sensors and physics are unchanged. It does not claim a real-world robot deployment.

## Launch the warehouse simulation

From the repository root:

```bash
bash simulation/start_warehouse_v2.sh --restart
```

Requires the existing `autofleet-desktop` Docker container, ROS 2 Humble / Gazebo Fortress, and the integrated AutoFleet navigation package under `~/autofleet-edge`. The launcher validates the SDF before restarting, stops the named SLAM/Nav2 sidecars, requests termination of the old named Gazebo servers even when owned by root, refuses to proceed if a conflicting process or legacy world remains visible, and launches the warehouse as the ubuntu user.

The startup pass requires actual warehouse model identities in Gazebo's live pose stream, one matching simulator server, required integration nodes, single ROS publishers, advancing timestamps, roughly 10 Hz LiDAR and 20 Hz odometry in **simulation time**, and sensor/clock agreement within one simulation second. It sends no movement command and leaves autonomy stopped. A failed check exits nonzero instead of reporting success. Examine `/tmp/robofix_warehouse_v2.log` in the simulation container on failure.

The runtime check is deliberately conservative and is not a collision or navigation certification. Slow systems, lost packets and stale DDS discovery can cause a failing check. Do not bypass the check to claim the warehouse is verified.

## Dashboard

The persistent Three.js scene imports a generated SDF geometry manifest: racks, rollers, walls, painted floor markings, and the original rover visuals match their model/link/visual transforms. The concrete platform, background building facade and lighting are presentation-only and do not create Gazebo collision geometry. The warehouse is explicitly a **static SDF reference**, not a live scene reconstruction. The robot XY and measured LiDAR returns are separate telemetry overlays; odometry is offset by the initial SDF spawn position. The dashboard assumes the simulation starts at that pose and does not verify the live world identity by itself.

Regenerate and check the browser manifest after editing the SDF:

```bash
python3 simulation/export_warehouse_geometry.py
python3 simulation/export_warehouse_geometry.py --check
```

SLAM/Nav2 sidecars must be started separately for live map/telemetry after the stationary smoke check passes. Use this workflow in simulation only. The dashboard now requires per-source message timestamp and receive-age evidence in addition to the snapshot file age. A restarted monitor resets displayed trajectory history. Old or unverified data is marked as such; stale scan overlays are hidden.

## Verification evidence

```bash
python3 -m unittest discover -s tests -p test_warehouse_runtime.py -v
PYTHONPATH=. .venv/bin/python -m pytest -q tests --import-mode=importlib
```

The new targeted warehouse tests were run in an environment without ROS or Docker: 18 passed. Ten direct freshness checks and five cache checks also passed; Python compilation and JavaScript/shell syntax checks succeeded. The full existing pytest suite, live ROS runtime and WebGL rendering need independent verification on a supported installation. Earlier local logs showed 112 baseline tests passing before these changes, not a new full-suite total. No 99.9% reliability, achieved goals, navigation accuracy, or live-map coverage result is asserted for this revision.

The freshness work adapts the existing `judges-feedback/fixes` branch; other judge-fix commits, especially motion relay and navigation evaluation improvements, remain separate and are not implicitly validated by this warehouse upgrade.
