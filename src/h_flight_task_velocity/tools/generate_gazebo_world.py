#!/usr/bin/env python3
"""Generate the Gazebo grid world from the mission waypoint YAML."""

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


GRID_STEP_M = 0.5
GRID_X_MAX_M = 3.0
GRID_Y_MAX_M = 4.0
GROUND_MARGIN_M = 1.0


def add_text(parent, tag, value, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    element.text = str(value)
    return element


def add_material(visual, ambient, diffuse=None, emissive=None):
    material = ET.SubElement(visual, "material")
    add_text(material, "ambient", ambient)
    add_text(material, "diffuse", diffuse or ambient)
    if emissive:
        add_text(material, "emissive", emissive)


def add_box_visual(link, name, pose, size, color):
    visual = ET.SubElement(link, "visual", {"name": name})
    add_text(visual, "pose", " ".join(f"{value:.6f}" for value in pose))
    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")
    add_text(box, "size", " ".join(f"{value:.6f}" for value in size))
    add_material(visual, color)


def add_cylinder_visual(link, name, x, y, radius, height, color):
    visual = ET.SubElement(link, "visual", {"name": name})
    add_text(visual, "pose", f"{x:.6f} {y:.6f} {height / 2:.6f} 0 0 0")
    geometry = ET.SubElement(visual, "geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    add_text(cylinder, "radius", f"{radius:.6f}")
    add_text(cylinder, "length", f"{height:.6f}")
    add_material(visual, color, emissive=color)


def load_waypoints(path):
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    return data["mission"]["waypoints"]


def build_world(waypoints):
    sdf = ET.Element("sdf", {"version": "1.9"})
    world = ET.SubElement(sdf, "world", {"name": "h_grid"})

    plugins = (
        ("gz-sim-physics-system", "gz::sim::systems::Physics", None),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands", None),
        (
            "gz-sim-scene-broadcaster-system",
            "gz::sim::systems::SceneBroadcaster",
            None,
        ),
        ("gz-sim-sensors-system", "gz::sim::systems::Sensors", "ogre2"),
        ("gz-sim-imu-system", "gz::sim::systems::Imu", None),
        ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure", None),
        ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer", None),
        ("gz-sim-navsat-system", "gz::sim::systems::NavSat", None),
        ("gz-sim-air-speed-system", "gz::sim::systems::AirSpeed", None),
    )
    for filename, name, render_engine in plugins:
        plugin = ET.SubElement(world, "plugin", {"filename": filename, "name": name})
        if render_engine:
            add_text(plugin, "render_engine", render_engine)

    add_text(world, "magnetic_field", "5.5645e-06 2.28758e-05 -4.23884e-05")
    atmosphere = ET.SubElement(world, "atmosphere", {"type": "adiabatic"})
    atmosphere.tail = "\n"
    coordinates = ET.SubElement(world, "spherical_coordinates")
    add_text(coordinates, "surface_model", "EARTH_WGS84")
    add_text(coordinates, "world_frame_orientation", "ENU")
    add_text(coordinates, "latitude_deg", "39.9042")
    add_text(coordinates, "longitude_deg", "116.4074")
    add_text(coordinates, "elevation", "30")
    add_text(coordinates, "heading_deg", "0")

    physics = ET.SubElement(world, "physics", {"name": "default", "type": "dart"})
    add_text(physics, "max_step_size", "0.004")
    add_text(physics, "real_time_factor", "1.0")
    add_text(physics, "real_time_update_rate", "250")
    add_text(world, "gravity", "0 0 -9.80665")

    scene = ET.SubElement(world, "scene")
    add_text(scene, "ambient", "0.75 0.75 0.75 1")
    add_text(scene, "background", "0.92 0.95 0.98 1")
    add_text(scene, "shadows", "true")

    gui = ET.SubElement(world, "gui", {"fullscreen": "false"})
    camera = ET.SubElement(gui, "camera", {"name": "grid_top_view"})
    # Looking down with this yaw makes +x point up and +y point left on screen.
    add_text(camera, "pose", "1.5 2.0 7.5 0 1.5708 0")
    add_text(camera, "view_controller", "orbit")

    light = ET.SubElement(world, "light", {"name": "sun", "type": "directional"})
    add_text(light, "pose", "0 0 10 0 0 0")
    add_text(light, "cast_shadows", "true")
    add_text(light, "diffuse", "0.8 0.8 0.8 1")
    add_text(light, "specular", "0.2 0.2 0.2 1")
    attenuation = ET.SubElement(light, "attenuation")
    add_text(attenuation, "range", "1000")
    add_text(attenuation, "constant", "0.9")
    add_text(attenuation, "linear", "0.01")
    add_text(attenuation, "quadratic", "0.001")
    add_text(light, "direction", "-0.5 0.2 -0.9")

    model = ET.SubElement(world, "model", {"name": "h_competition_grid"})
    add_text(model, "static", "true")
    link = ET.SubElement(model, "link", {"name": "field"})

    ground_x = GRID_X_MAX_M + 2 * GROUND_MARGIN_M
    ground_y = GRID_Y_MAX_M + 2 * GROUND_MARGIN_M
    collision = ET.SubElement(link, "collision", {"name": "ground_collision"})
    add_text(
        collision,
        "pose",
        f"{GRID_X_MAX_M / 2:.3f} {GRID_Y_MAX_M / 2:.3f} -0.025 0 0 0",
    )
    geometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(geometry, "box")
    add_text(box, "size", f"{ground_x:.3f} {ground_y:.3f} 0.05")
    add_box_visual(
        link,
        "ground",
        (GRID_X_MAX_M / 2, GRID_Y_MAX_M / 2, -0.025, 0, 0, 0),
        (ground_x, ground_y, 0.05),
        "0.82 0.85 0.86 1",
    )

    grid_color = "0.32 0.36 0.39 1"
    grid_height = 0.006
    count_x = round(GRID_X_MAX_M / GRID_STEP_M)
    count_y = round(GRID_Y_MAX_M / GRID_STEP_M)
    for index in range(count_x + 1):
        x = index * GRID_STEP_M
        add_box_visual(
            link,
            f"grid_x_{index}",
            (x, GRID_Y_MAX_M / 2, grid_height / 2, 0, 0, 0),
            (0.012, GRID_Y_MAX_M + 0.012, grid_height),
            grid_color,
        )
    for index in range(count_y + 1):
        y = index * GRID_STEP_M
        add_box_visual(
            link,
            f"grid_y_{index}",
            (GRID_X_MAX_M / 2, y, grid_height / 2, 0, 0, 0),
            (GRID_X_MAX_M + 0.012, 0.012, grid_height),
            grid_color,
        )

    route_color = "0.02 0.25 0.95 1"
    route_height = 0.014
    points = [(0.0, 0.0)] + [(float(wp["x"]), float(wp["y"])) for wp in waypoints]
    for index, (start, end) in enumerate(zip(points, points[1:])):
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        add_box_visual(
            link,
            f"route_{index:02d}",
            (
                (start[0] + end[0]) / 2,
                (start[1] + end[1]) / 2,
                grid_height + route_height / 2,
                0,
                0,
                math.atan2(dy, dx),
            ),
            (length, 0.045, route_height),
            route_color,
        )

    unique_points = []
    for point in points:
        if point not in unique_points:
            unique_points.append(point)
    for index, (x, y) in enumerate(unique_points):
        add_cylinder_visual(
            link,
            f"waypoint_{index:02d}",
            x,
            y,
            0.035,
            0.025,
            "0.90 0.95 1.00 1",
        )
    add_cylinder_visual(
        link,
        "start_finish_A9_B1",
        0.0,
        0.0,
        0.075,
        0.035,
        "0.95 0.03 0.02 1",
    )

    return ET.ElementTree(sdf)


def main():
    package_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mission",
        type=Path,
        default=package_root / "config" / "h_map_mission_velocity.yaml",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=package_root / "worlds" / "h_grid.sdf",
    )
    args = parser.parse_args()

    waypoints = load_waypoints(args.mission)
    tree = build_world(waypoints)
    ET.indent(tree, space="  ")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    print(f"Generated {args.output} from {len(waypoints)} waypoints")


if __name__ == "__main__":
    main()
