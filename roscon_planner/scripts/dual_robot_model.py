"""Build the complete two-arm cell or a six-joint planning snapshot.

The selected arm keeps canonical names so its existing MDN checkpoint still fits.
The other arm becomes fixed collision geometry at its last displayed joint pose.
"""

import copy
import math
import xml.etree.ElementTree as ET

import numpy as np

ROBOTS = ("robot_1", "robot_2")
MOUNTS = (np.array([0.0, -0.9, 0.0]), np.array([0.0, 0.9, 0.0]))
JOINTS = tuple(f"joint_{i}" for i in range(1, 7))


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (
        math.cos(r),
        math.sin(r),
        math.cos(p),
        math.sin(p),
        math.cos(y),
        math.sin(y),
    )
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def rpy(matrix):
    pitch = math.atan2(-matrix[2, 0], math.hypot(matrix[0, 0], matrix[1, 0]))
    if abs(math.cos(pitch)) > 1e-9:
        return [
            math.atan2(matrix[2, 1], matrix[2, 2]),
            pitch,
            math.atan2(matrix[1, 0], matrix[0, 0]),
        ]
    return [0.0, pitch, math.atan2(-matrix[0, 1], matrix[1, 1])]


def numbers(values):
    return " ".join(format(float(value), ".17g") for value in values)


def arm_elements(xml, prefix="", fixed_joints=None):
    root = ET.fromstring(xml)
    elements = []
    for original in root:
        element = copy.deepcopy(original)
        if element.tag not in ("link", "joint", "material"):
            continue
        if element.tag == "material":
            elements.append(element)
            continue
        name = element.attrib["name"]
        element.set("name", prefix + name)
        if element.tag == "joint":
            for tag in ("parent", "child"):
                element.find(tag).set("link", prefix + element.find(tag).attrib["link"])
            if fixed_joints is not None and element.attrib["type"] != "fixed":
                if name not in fixed_joints or element.attrib["type"] != "revolute":
                    raise ValueError(
                        "The dual demo expects the six bounded IRB1300 revolute joints"
                    )
                origin = element.find("origin")
                if origin is None:
                    origin = ET.SubElement(element, "origin")
                angles = [float(v) for v in origin.get("rpy", "0 0 0").split()]
                axis = np.array(
                    [float(v) for v in element.find("axis").get("xyz").split()]
                )
                axis /= np.linalg.norm(axis)
                x, y, z = axis
                skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                angle = fixed_joints[name]
                motion = (
                    np.eye(3)
                    + math.sin(angle) * skew
                    + (1 - math.cos(angle)) * (skew @ skew)
                )
                origin.set("rpy", numbers(rpy(rotation(angles) @ motion)))
                element.set("type", "fixed")
                for tag in ("axis", "limit", "dynamics", "safety_controller"):
                    child = element.find(tag)
                    if child is not None:
                        element.remove(child)
        elements.append(element)
    return elements


def mount(root, name, parent, child, position):
    joint = ET.SubElement(root, "joint", name=name, type="fixed")
    ET.SubElement(joint, "parent", link=parent)
    ET.SubElement(joint, "child", link=child)
    ET.SubElement(joint, "origin", xyz=numbers(position), rpy="0 0 0")


def visual_model(xml):
    root = ET.Element("robot", name="two_irb1300")
    ET.SubElement(root, "link", name="world")
    for robot, position in zip(ROBOTS, MOUNTS):
        root.extend(arm_elements(xml, robot + "_"))
        mount(root, robot + "_mount", "world", robot + "_base_link", position)
    return ET.tostring(root, encoding="unicode")


def planning_snapshot(xml, scene, active, positions):
    """Return URDF and scene in the active arm's base frame; check ALL inter-arm pairs."""
    other = 1 - active
    prefix = ROBOTS[other] + "_"
    root = ET.Element("robot", name="active_irb1300")
    root.extend(arm_elements(xml))
    root.extend(arm_elements(xml, prefix, dict(zip(JOINTS, positions[other]))))
    mount(
        root,
        "other_robot_mount",
        "base_link",
        prefix + "base_link",
        MOUNTS[other] - MOUNTS[active],
    )
    environment = copy.deepcopy(scene)
    # Adjacent-link exclusions apply within each arm only, never across the mounting joint.
    disabled = list(scene.get("disabled_self_collisions", []))
    if scene.get("ignore_adjacent_links", True):
        for joint in ET.fromstring(xml).findall("joint"):
            disabled.append(
                [joint.find("parent").get("link"), joint.find("child").get("link")]
            )
    environment["ignore_adjacent_links"] = False
    environment["disabled_self_collisions"] = disabled + [
        [prefix + a, prefix + b] for a, b in disabled
    ]
    for obj in environment.get("objects", []):
        obj["position"] = (
            np.array(obj.get("position", [0.0, 0.0, 0.0])) - MOUNTS[active]
        ).tolist()
    return ET.tostring(root, encoding="unicode"), environment


def world_environment(scene):
    """Prefix only within-arm exclusions; every inter-arm pair remains enabled."""
    environment = copy.deepcopy(scene)
    disabled = scene.get("disabled_self_collisions", [])
    environment["disabled_self_collisions"] = [
        [robot + "_" + a, robot + "_" + b] for robot in ROBOTS for a, b in disabled
    ]
    return environment
