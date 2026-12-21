"""Export static Warehouse V2 visuals for the browser digital twin.

The scene keeps SDF model/link/visual poses separately so rotations compose
without approximations. Box/cylinder/sphere visuals are rendered; ground uses the dashboard's
textured platform. The robot mesh uses its model-local visual poses.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "simulation/robofix_warehouse_v2.sdf"
TARGET = ROOT / "components/robofix_visuals/robofix_scene/warehouse_geometry.js"


def numbers(element, path, default=None):
    value = element.findtext(path)
    return [float(x) for x in value.split()] if value else default


def pose(element):
    p = element.find("pose")
    if p is not None and p.attrib:
        raise ValueError("Relative pose frames require explicit transform resolution")
    result = numbers(element, "pose", [0.0] * 6)
    if len(result) != 6:
        raise ValueError("Expected an SDF six-value pose")
    return result


def export_geometry(source=SOURCE):
    world = ET.parse(source).getroot().find("world")
    objects, robot_objects = [], []
    for model in world.findall("model"):
        if model.get("name") == "ground_plane":
            continue
        is_robot = model.get("name") == "vehicle_blue"
        if not is_robot and model.findtext("static") != "true":
            raise ValueError(f"Unexpected non-static model: {model.get('name')}")
        for link in model.findall("link"):
            for visual in link.findall("visual"):
                geometry = visual.find("geometry")
                kind = geometry[0].tag
                if kind == "box":
                    size = numbers(geometry, "box/size")
                elif kind == "cylinder":
                    size = [float(geometry.findtext("cylinder/radius")), float(geometry.findtext("cylinder/length"))]
                elif kind == "sphere":
                    size = [float(geometry.findtext("sphere/radius"))]
                else:
                    raise ValueError(f"Unsupported static geometry: {kind}")
                (robot_objects if is_robot else objects).append({
                    "model": model.get("name"), "name": visual.get("name"),
                    "poses": ([pose(link), pose(visual)] if is_robot else [pose(model), pose(link), pose(visual)]),
                    "kind": kind, "size": size,
                    "color": numbers(visual, "material/diffuse", [0.5, 0.5, 0.5, 1])[:3],
                })
    robot = world.find("./model[@name='vehicle_blue']")
    lidar = robot.find("./link[@name='lidar_link']")
    return {"world": world.get("name"), "source": source.name, "robot_spawn": pose(robot),
            "objects": objects, "robot_objects": robot_objects,
            "lidar_poses": [pose(lidar), pose(lidar.find("sensor"))]}


def render_manifest(source=SOURCE):
    return "// Generated from SDF by simulation/export_warehouse_geometry.py; do not edit.\nexport default " + json.dumps(export_geometry(source), separators=(",", ":")) + ";\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    data = render_manifest()
    if args.check:
        if TARGET.read_text() != data:
            raise SystemExit("Warehouse geometry is stale. Regenerate it before committing.")
        print("Warehouse geometry matches SDF.")
    else:
        TARGET.write_text(data)
        print("Wrote", TARGET)


if __name__ == "__main__":
    main()
