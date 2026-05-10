#!/usr/bin/env python3

"""Generate a simple URDF model for the SCARA RRP simulator."""

from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def xyz(x: float, y: float, z: float) -> str:
    return f"{x:.6g} {y:.6g} {z:.6g}"


def rpy(roll: float, pitch: float, yaw: float) -> str:
    return f"{roll:.6g} {pitch:.6g} {yaw:.6g}"


def add_origin(parent: ET.Element, xyz_value: str, rpy_value: str = "0 0 0") -> None:
    ET.SubElement(parent, "origin", {"xyz": xyz_value, "rpy": rpy_value})


def add_inertial(link: ET.Element, mass: float, ixx: float, iyy: float, izz: float) -> None:
    inertial = ET.SubElement(link, "inertial")
    add_origin(inertial, "0 0 0")
    ET.SubElement(inertial, "mass", {"value": f"{mass:.6g}"})
    ET.SubElement(
        inertial,
        "inertia",
        {
            "ixx": f"{ixx:.6g}",
            "ixy": "0",
            "ixz": "0",
            "iyy": f"{iyy:.6g}",
            "iyz": "0",
            "izz": f"{izz:.6g}",
        },
    )


def add_box_visual_collision(
    link: ET.Element,
    name: str,
    size: tuple[float, float, float],
    origin_xyz: tuple[float, float, float],
    color: str,
) -> None:
    for tag in ("visual", "collision"):
        element = ET.SubElement(link, tag)
        add_origin(element, xyz(*origin_xyz))
        geometry = ET.SubElement(element, "geometry")
        ET.SubElement(geometry, "box", {"size": xyz(*size)})
        if tag == "visual":
            material = ET.SubElement(element, "material", {"name": name})
            ET.SubElement(material, "color", {"rgba": color})


def add_cylinder_visual_collision(
    link: ET.Element,
    name: str,
    radius: float,
    length: float,
    origin_xyz: tuple[float, float, float],
    color: str,
) -> None:
    for tag in ("visual", "collision"):
        element = ET.SubElement(link, tag)
        add_origin(element, xyz(*origin_xyz))
        geometry = ET.SubElement(element, "geometry")
        ET.SubElement(
            geometry,
            "cylinder",
            {"radius": f"{radius:.6g}", "length": f"{length:.6g}"},
        )
        if tag == "visual":
            material = ET.SubElement(element, "material", {"name": name})
            ET.SubElement(material, "color", {"rgba": color})


def add_revolute_joint(
    robot: ET.Element,
    name: str,
    parent: str,
    child: str,
    origin_xyz: tuple[float, float, float],
    lower: float,
    upper: float,
) -> None:
    joint = ET.SubElement(robot, "joint", {"name": name, "type": "revolute"})
    add_origin(joint, xyz(*origin_xyz))
    ET.SubElement(joint, "parent", {"link": parent})
    ET.SubElement(joint, "child", {"link": child})
    ET.SubElement(joint, "axis", {"xyz": "0 0 1"})
    ET.SubElement(
        joint,
        "limit",
        {
            "lower": f"{lower:.6g}",
            "upper": f"{upper:.6g}",
            "effort": "80",
            "velocity": "8",
        },
    )


def add_prismatic_joint(
    robot: ET.Element,
    name: str,
    parent: str,
    child: str,
    origin_xyz: tuple[float, float, float],
    lower: float,
    upper: float,
) -> None:
    joint = ET.SubElement(robot, "joint", {"name": name, "type": "prismatic"})
    add_origin(joint, xyz(*origin_xyz))
    ET.SubElement(joint, "parent", {"link": parent})
    ET.SubElement(joint, "child", {"link": child})
    ET.SubElement(joint, "axis", {"xyz": "0 0 -1"})
    ET.SubElement(
        joint,
        "limit",
        {
            "lower": f"{lower:.6g}",
            "upper": f"{upper:.6g}",
            "effort": "300",
            "velocity": "2",
        },
    )


def build_robot(args: argparse.Namespace) -> ET.Element:
    robot = ET.Element("robot", {"name": args.robot_name})

    base = ET.SubElement(robot, "link", {"name": "base_link"})
    add_inertial(base, args.base_mass, 0.01, 0.01, 0.01)
    add_cylinder_visual_collision(
        base,
        "base_gray",
        args.base_radius,
        args.base_height,
        (0.0, 0.0, args.base_height / 2.0),
        "0.35 0.37 0.40 1.0",
    )

    link1 = ET.SubElement(robot, "link", {"name": "link1"})
    add_inertial(link1, args.m1, 0.01, 0.01, args.i1)
    add_box_visual_collision(
        link1,
        "link1_blue",
        (args.l1, args.arm_width, args.arm_height),
        (args.l1 / 2.0, 0.0, args.base_height),
        "0.10 0.36 0.70 1.0",
    )

    link2 = ET.SubElement(robot, "link", {"name": "link2"})
    add_inertial(link2, args.m2, 0.01, 0.01, args.i2)
    add_box_visual_collision(
        link2,
        "link2_green",
        (args.l2, args.arm_width, args.arm_height),
        (args.l2 / 2.0, 0.0, args.base_height),
        "0.10 0.55 0.36 1.0",
    )

    slider = ET.SubElement(robot, "link", {"name": "tool_slider"})
    add_inertial(slider, args.m3, 0.002, 0.002, 0.002)
    add_cylinder_visual_collision(
        slider,
        "slider_orange",
        args.tool_radius,
        args.l3,
        (0.0, 0.0, args.base_height - args.l3 / 2.0),
        "0.86 0.38 0.12 1.0",
    )

    add_revolute_joint(
        robot,
        "joint1",
        "base_link",
        "link1",
        (0.0, 0.0, 0.0),
        args.revolute_lower,
        args.revolute_upper,
    )
    add_revolute_joint(
        robot,
        "joint2",
        "link1",
        "link2",
        (args.l1, 0.0, 0.0),
        args.revolute_lower,
        args.revolute_upper,
    )
    add_prismatic_joint(
        robot,
        "joint3",
        "link2",
        "tool_slider",
        (args.l2, 0.0, 0.0),
        0.0,
        args.prismatic_upper,
    )

    return robot


def parse_args() -> argparse.Namespace:
    package_root = Path(__file__).resolve().parents[1]
    default_output = package_root / "urdf" / "scara.urdf"

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=default_output)
    parser.add_argument("--robot-name", default="scara_rrp")

    parser.add_argument("--l1", type=float, default=0.250)
    parser.add_argument("--l2", type=float, default=0.250)
    parser.add_argument("--l3", type=float, default=0.245)
    parser.add_argument("--m1", type=float, default=2.4312)
    parser.add_argument("--m2", type=float, default=3.7860)
    parser.add_argument("--m3", type=float, default=0.5552)
    parser.add_argument("--i1", type=float, default=0.03219)
    parser.add_argument("--i2", type=float, default=0.03376)

    parser.add_argument("--base-mass", type=float, default=1.0)
    parser.add_argument("--base-radius", type=float, default=0.09)
    parser.add_argument("--base-height", type=float, default=0.04)
    parser.add_argument("--arm-width", type=float, default=0.055)
    parser.add_argument("--arm-height", type=float, default=0.035)
    parser.add_argument("--tool-radius", type=float, default=0.022)

    parser.add_argument("--revolute-lower", type=float, default=-3.141592653589793)
    parser.add_argument("--revolute-upper", type=float, default=3.141592653589793)
    parser.add_argument("--prismatic-upper", type=float, default=0.245)

    return parser.parse_args()


def main() -> int:
    args = parse_args()
    robot = build_robot(args)
    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(args.output, encoding="utf-8", xml_declaration=True)
    print(f"Wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
