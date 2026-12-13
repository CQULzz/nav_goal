"""Generate the self-contained Gazebo Classic world for the AEDE valley C and no-bay control."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

START = (14.9, 24.1, math.pi / 2)
GOAL = (14.9, 4.1, 3 * math.pi / 2)


def boxes(no_bay=False):
    """Rectangle complement of the T1 scene on [0,30) x [0,30), in metres."""
    left, right = (14.2, 15.8) if no_bay else (10., 20.)
    return [
        (0., 0., 30., 2.),
        (0., 26., 30., 30.),
        (0., 10., 14.2, 26.),
        (15.8, 10., 30., 26.),
        (0., 2., left, 10.),
        (right, 2., 30., 10.),
    ]


def check_geometry(path, no_bay=False):
    """Read back SDF collisions and compare against all 22,500 T1 cell labels."""
    scene = ET.parse(path).find('world')
    actual = []
    for model in scene.findall('model'):
        if model.get('name') in ('ground', 'robot', 'camera', 'lidar'):
            continue
        if model.findtext('static') != 'true' or len(model.findall('link/collision')) != 1:
            raise ValueError('unexpected wall model')
        x, y, z, roll, pitch, yaw = map(float, model.findtext('pose').split())
        dx, dy, dz = map(float, model.findtext('link/collision/geometry/box/size').split())
        if (z, roll, pitch, yaw, dz) != (1., 0., 0., 0., 2.):
            raise ValueError('wall must be vertical, axis-aligned and 2 m tall')
        actual.append((x-dx/2, y-dy/2, x+dx/2, y+dy/2))
    expected = boxes(no_bay)
    if len(actual) != len(expected) or any(math.dist(a,b) > 1e-9 for a,b in zip(actual,expected)):
        raise ValueError('wall layout differs from specified variant')
    for i in range(150):
        for j in range(150):
            x, y = (i+.5)/5, (j+.5)/5
            free = (71 <= i < 79 and 10 <= j < 130) or (
                not no_bay and 50 <= i < 100 and 10 <= j < 50)
            if free == any(a <= x < c and b <= y < d for a,b,c,d in actual):
                raise ValueError(f'T1 geometry mismatch at ({i},{j})')
    return actual


def _set(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def _static(world, name, rect=None):
    model = ET.SubElement(world, "model", name=name)
    _set(model, "static", "true")
    if rect is not None:
        x0, y0, x1, y1 = rect
        _set(model, "pose", f"{(x0+x1)/2:.2f} {(y0+y1)/2:.2f} 1 0 0 0")
    link = ET.SubElement(model, "link", name="body")
    for kind in ("collision", "visual"):
        geom = ET.SubElement(ET.SubElement(link, kind, name=kind), "geometry")
        if rect is None:
            plane = ET.SubElement(geom, "plane")
            _set(plane, "normal", "0 0 1")
            _set(plane, "size", "50 50")
        else:
            _set(ET.SubElement(geom, "box"), "size", f"{x1-x0:.2f} {y1-y0:.2f} 2")


def _carrier(world, name, yaw):
    # Independent movable bodies. AEDE sets the pose of each by model name.
    # No collision shape on any carrier can contaminate the horizontal rays.
    model = ET.SubElement(world, "model", name=name)
    _set(model, "static", "false")
    _set(model, "pose", f"{START[0]} {START[1]} 0.75 0 0 {yaw}")
    link = ET.SubElement(model, "link", name=name + "_link")
    _set(link, "gravity", "false")
    inertial = ET.SubElement(link, "inertial")
    _set(inertial, "mass", 1)
    inertia = ET.SubElement(inertial, "inertia")
    for axis in ("ixx", "iyy", "izz"):
        _set(inertia, axis, 0.01)
    return link


def _scanner(link):
    sensor = ET.SubElement(link, "sensor", name="scan", type="ray")
    _set(sensor, "always_on", "true")
    _set(sensor, "update_rate", 15)
    _set(sensor, "visualize", "false")
    ray = ET.SubElement(sensor, "ray")
    scan = ET.SubElement(ray, "scan")
    for axis, beams, angle in (("horizontal", 1441, math.pi), ("vertical", 1, 0)):
        sweep = ET.SubElement(scan, axis)
        _set(sweep, "samples", beams)
        _set(sweep, "resolution", 1)
        _set(sweep, "min_angle", -angle)
        _set(sweep, "max_angle", angle)
    limits = ET.SubElement(ray, "range")
    _set(limits, "min", 0.05)
    _set(limits, "max", 5.3)
    _set(limits, "resolution", 0.001)
    plugin = ET.SubElement(sensor, "plugin", name="pilot_laser",
                           filename="libgazebo_ros_ray_sensor.so")
    ros = ET.SubElement(plugin, "ros")
    _set(ros, "namespace", "/pilot")
    _set(ros, "remapping", "~/out:=scan")
    _set(plugin, "output_type", "sensor_msgs/LaserScan")
    _set(plugin, "frame_name", "lidar")


def write(path: Path, no_bay: bool):
    """Write an SDF world using only native primitives and ROS 2 plugins."""
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name="default")
    _set(world, "gravity", "0 0 0")
    physics = ET.SubElement(world, "physics", name="pilot_ode", type="ode")
    _set(physics, "max_step_size", 0.001)
    _set(physics, "real_time_factor", 1)
    _set(physics, "real_time_update_rate", 1000)
    state = ET.SubElement(world, "plugin", name="pilot_state", filename="libgazebo_ros_state.so")
    _set(ET.SubElement(state, "ros"), "namespace", "/pilot")
    _static(world, "ground")
    for number, rect in enumerate(boxes(no_bay)):
        _static(world, f"wall_{number}", rect)
    _carrier(world, "robot", START[2])
    _carrier(world, "camera", 0)
    _scanner(_carrier(world, "lidar", 0))
    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)
