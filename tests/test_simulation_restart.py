"""Simulation restart regression checks for the single Gazebo clock source."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
START_SCRIPT = ROOT / "simulation" / "start_single_robot.sh"


def _restart_block():
    script = START_SCRIPT.read_text()
    return script.split(
        'if [[ "$RESTART" == "1" ]]; then', 1
    )[1].split("\nfi\n", 1)[0]


def test_restart_cleanup_uses_root_for_legacy_owned_processes():
    restart_block = _restart_block()
    assert 'docker exec --user root "$CONTAINER" bash -lc' in restart_block
    assert '[i]gn gazebo -s -r /tmp/robofix_single_robot.sdf' in restart_block
    assert 'parameter_bridge' in restart_block
    assert 'physical_ai_sensors.launch.py' in restart_block


def test_restart_cleanup_does_not_target_arbitrary_gazebo_worlds():
    restart_block = _restart_block()
    assert "/tmp/robofix_warehouse_v2.sdf" not in restart_block
    assert "pkill -f 'ign gazebo'" not in restart_block
    script = START_SCRIPT.read_text()
    assert 'pgrep -f "[i]gn gazebo -s -r /tmp/robofix_single_robot.sdf"' in script
