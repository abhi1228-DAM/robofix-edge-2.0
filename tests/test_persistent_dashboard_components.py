from pathlib import Path

ROOT = Path(__file__).parents[1]
COMPONENT_ROOT = ROOT / "components" / "robofix_visuals"


def test_3d_scene_component_keeps_renderer_state_and_accepts_snapshots():
    html = (COMPONENT_ROOT / "robofix_scene" / "index.html").read_text()
    frontend = (COMPONENT_ROOT / "scene_component.js").read_text()

    assert "let LIVE_ODOMETRY = {};" in html
    assert "window.updateRoboFixSnapshot" in html
    assert "Streamlit.RENDER_EVENT" in frontend
    assert "window.updateRoboFixSnapshot(snapshot)" in frontend
    assert "controls.autoRotate = false" in html


def test_slam_map_component_updates_existing_canvas():
    html = (COMPONENT_ROOT / "robofix_map" / "index.html").read_text()
    frontend = (COMPONENT_ROOT / "map_component.js").read_text()

    assert "let DATA = {};" in html
    assert "window.updateRoboFixMap" in html
    assert 'id="safety"' in html
    assert "DATA.safety" in html
    assert "Streamlit.RENDER_EVENT" in frontend
    assert "window.updateRoboFixMap(snapshot)" in frontend


def test_component_assets_are_built_and_referenced_by_python():
    for name in ("robofix_scene", "robofix_map"):
        assert (COMPONENT_ROOT / name / "index.html").is_file()
        assert (COMPONENT_ROOT / name / "component.js").is_file()

    scene_source = (ROOT / "robofix_3d_scene.py").read_text()
    map_source = (ROOT / "mapping_display.py").read_text()
    assert "robofix_persistent_3d_scene_v1" in scene_source
    assert "robofix_persistent_slam_map_v1" in map_source


def test_live_snapshot_exposes_independent_velocity_relay_status():
    snapshot_source = (ROOT / "deployment" / "physical_ai" / "scripts" / "live_map_snapshot.py").read_text()
    assert "/robofix/safety/status" in snapshot_source
    assert '"safety": self.safety_status or "WAITING_FOR_RELAY"' in snapshot_source
