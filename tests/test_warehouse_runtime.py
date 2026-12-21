import unittest
from collections import Counter
from pathlib import Path
from subprocess import run
import xml.etree.ElementTree as ET

from simulation.export_warehouse_geometry import export_geometry, render_manifest, SOURCE, TARGET
from simulation.warehouse_smoke import REQUIRED_MODELS, check_scene, check_stamps, check_streams

ROOT = Path(__file__).resolve().parents[1]


def stream(hz, start=10, duration=4):
    return [start + i / hz for i in range(hz * duration + 1)]


def coherent():
    return {"clock": stream(50), "scan": stream(10), "odom": stream(20)}


class WarehouseRuntimeTests(unittest.TestCase):
    def test_scene_accepts_complete_models(self):
        self.assertEqual(set(check_scene({"pose": [{"name": n} for n in REQUIRED_MODELS]})), REQUIRED_MODELS)

    def test_scene_rejects_old_arena(self):
        with self.assertRaisesRegex(ValueError, "Wrong world"):
            check_scene({"pose": [{"name": "vehicle_blue"}, {"name": "obstacle_a"}]})

    def test_scene_rejects_mixed_world(self):
        with self.assertRaises(ValueError):
            check_scene({"pose": [{"name": n} for n in REQUIRED_MODELS | {"obstacle_a"}]})

    def test_scene_rejects_missing_conveyor(self):
        with self.assertRaises(ValueError):
            check_scene({"pose": [{"name": n} for n in REQUIRED_MODELS - {"loading_conveyor"}]})

    def test_simulated_rates(self):
        rates = check_streams(coherent())
        self.assertAlmostEqual(rates["scan"], 10)
        self.assertAlmostEqual(rates["odom"], 20)

    def test_rejects_double_lidar_rate(self):
        samples = coherent()
        samples["scan"] = stream(20)
        with self.assertRaisesRegex(ValueError, "expected"):
            check_streams(samples)

    def test_rejects_double_odometry_rate(self):
        samples = coherent()
        samples["odom"] = stream(40)
        with self.assertRaisesRegex(ValueError, "expected"):
            check_streams(samples)

    def test_rejects_old_clock_epoch(self):
        samples = coherent()
        samples["scan"] = stream(10, 1000)
        with self.assertRaisesRegex(ValueError, "simulation second"):
            check_streams(samples)

    def test_rejects_backward_stamp(self):
        samples = coherent()
        samples["clock"][20] -= 2
        with self.assertRaisesRegex(ValueError, "backward"):
            check_streams(samples)

    def test_rejects_duplicate_stamp(self):
        with self.assertRaises(ValueError):
            check_stamps([1, 2, 2, 3, 4], 10)

    def test_rejects_insufficient_samples(self):
        with self.assertRaises(ValueError):
            check_stamps([1, 2])

    def test_rejects_nonfinite_stamp(self):
        with self.assertRaises(ValueError):
            check_stamps([1, 2, float("nan"), 3, 4])

    def test_robot_unchanged_from_original(self):
        def robot(path):
            e = ET.parse(path).find("./world/model[@name='vehicle_blue']")
            return ET.canonicalize(ET.tostring(e, encoding="unicode"), strip_text=True)
        self.assertEqual(robot(SOURCE), robot(ROOT / "simulation/robofix_single_robot.sdf"))

    def test_dashboard_static_geometry_counts(self):
        manifest = export_geometry()
        models = Counter(i["model"] for i in manifest["objects"])
        self.assertEqual(models["warehouse_rack_row_a"], 24)
        self.assertEqual(models["warehouse_rack_row_b"], 24)
        self.assertEqual(models["loading_conveyor"], 14)
        self.assertEqual(models["arena_visual_dressing"], 31)
        self.assertEqual(len(manifest["robot_objects"]), 9)
        self.assertFalse(any(n.startswith("obstacle_") for n in models))

    def test_roller_rotation_and_spawn(self):
        manifest = export_geometry()
        rollers = [v for v in manifest["objects"] if v["model"] == "loading_conveyor" and v["name"].startswith("roller_")]
        self.assertEqual(len(rollers), 4)
        self.assertEqual([r["poses"][-1][1] for r in rollers], [-.55, -.18, .18, .55])
        self.assertTrue(all(abs(r["poses"][-1][4] - 1.5708) < 1e-6 for r in rollers))
        self.assertEqual(manifest["robot_spawn"][:3], [0, 2, .325])

    def test_generated_manifest_is_current(self):
        self.assertEqual(TARGET.read_text(), render_manifest())

    def test_launcher_syntax(self):
        self.assertEqual(run(["bash", "-n", str(ROOT / "simulation/start_warehouse_v2.sh")]).returncode, 0)

    def test_launcher_requires_restart(self):
        proc = run(["bash", str(ROOT / "simulation/start_warehouse_v2.sh")], capture_output=True)
        self.assertEqual(proc.returncode, 2)


if __name__ == "__main__":
    unittest.main()
