#!/usr/bin/env python3
from __future__ import annotations

import argparse
import re
from pathlib import Path

CELL_SIZE = 0.4
ZONE_HALF_SIZE = 0.1980
MAX_TASKS = 16


def extract_prefix(xml: str) -> str:
    marker = "  <worldbody>"
    idx = xml.find(marker)
    if idx < 0:
        raise RuntimeError("Cannot find <worldbody> in template XML.")
    return xml[:idx]


def extract_r1_body(xml: str) -> str:
    start_marker = '    <body name="r1_link0"'
    start = xml.find(start_marker)
    if start < 0:
        raise RuntimeError("Cannot find r1_link0 body in template XML.")

    pos = start
    depth = 0
    body_open = re.compile(r"<body\b")
    body_close = re.compile(r"</body>")

    while pos < len(xml):
        next_open = body_open.search(xml, pos)
        next_close = body_close.search(xml, pos)

        if next_close is None:
            raise RuntimeError("Failed while parsing r1 body.")

        if next_open is not None and next_open.start() < next_close.start():
            depth += 1
            pos = next_open.end()
        else:
            depth -= 1
            pos = next_close.end()
            if depth == 0:
                return xml[start:pos]

    raise RuntimeError("Could not extract complete r1 body.")


def replace_robot_id(robot_block: str, robot_id: int, x: float, y: float) -> str:
    block = robot_block
    block = re.sub(r"\br1_", f"r{robot_id}_", block)
    block = re.sub(r"\br1_link", f"r{robot_id}_link", block)

    block = re.sub(
        r'(<body name="r\d+_link0" pos=")[^"]+(" childclass="omx">)',
        rf'\g<1>{x:.3f} {y:.3f} 0\2',
        block,
        count=1,
    )

    return block


def generate_grid_lines(grid_size: int) -> str:
    total_span = grid_size * CELL_SIZE
    center = total_span / 2.0
    half = total_span / 2.0

    lines = []
    lines.append("    <!-- Grid lines -->")

    for i in range(grid_size + 1):
        y = i * CELL_SIZE
        lines.append(
            f'    <geom type="box" size="{half:.3f} 0.002 0.002" '
            f'pos="{center:.3f} {y:.3f} 0.002" '
            f'rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0"/>'
        )

    for i in range(grid_size + 1):
        x = i * CELL_SIZE
        lines.append(
            f'    <geom type="box" size="0.002 {half:.3f} 0.002" '
            f'pos="{x:.3f} {center:.3f} 0.002" '
            f'rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0"/>'
        )

    return "\n".join(lines)


def zone_center(zone_id: int, grid_size: int) -> tuple[float, float]:
    idx = zone_id - 1
    row = idx // grid_size
    col = idx % grid_size

    x = col * CELL_SIZE + CELL_SIZE / 2.0
    y = (grid_size - 1 - row) * CELL_SIZE + CELL_SIZE / 2.0

    return x, y


def robot_center(robot_id: int, grid_size: int) -> tuple[float, float]:
    robot_grid_size = grid_size - 1
    idx = robot_id - 1
    row = idx // robot_grid_size
    col = idx % robot_grid_size

    x = (col + 1) * CELL_SIZE
    y = (grid_size - 1 - row) * CELL_SIZE

    return x, y


def generate_zones(grid_size: int) -> str:
    lines = []
    lines.append("    <!-- Zone labels -->")

    total_zones = grid_size * grid_size

    for zone_id in range(1, total_zones + 1):
        x, y = zone_center(zone_id, grid_size)
        row = (zone_id - 1) // grid_size
        col = (zone_id - 1) % grid_size

        rgba = "0.75 0.82 0.90 1" if (row + col) % 2 == 0 else "0.55 0.65 0.78 1"

        lines.append("")
        lines.append(f"    <!-- Zone {zone_id} -->")
        lines.append(
            f'    <geom name="zone_{zone_id}" type="box" size="{ZONE_HALF_SIZE:.4f} {ZONE_HALF_SIZE:.4f} 0.001"'
        )
        lines.append(
            f'          pos="{x:.3f} {y:.3f} 0.001" rgba="{rgba}" contype="0" conaffinity="0"/>'
        )
        lines.append(
            f'    <site name="zone_{zone_id}_label" type="sphere" size="0.001"'
        )
        lines.append(
            f'          pos="{x:.3f} {y:.3f} 0.002" rgba="0 0 0 0"/>'
        )

    return "\n".join(lines)


def generate_robots(grid_size: int, r1_template: str) -> str:
    total_robots = (grid_size - 1) ** 2
    lines = []
    lines.append("    <!-- Robots -->")

    for robot_id in range(1, total_robots + 1):
        x, y = robot_center(robot_id, grid_size)
        lines.append("")
        lines.append(f"    <!-- OMX Robot {robot_id} at ({x:.2f}, {y:.2f}) -->")
        lines.append(replace_robot_id(r1_template, robot_id, x, y))

    return "\n".join(lines)


def generate_objects_and_markers(max_tasks: int = MAX_TASKS) -> str:
    colors = [
        "0.90 0.20 0.20 1",  # 1 red
        "0.20 0.20 0.90 1",  # 2 blue
        "0.90 0.90 0.20 1",  # 3 yellow
        "0.90 0.50 0.10 1",  # 4 orange
        "0.20 0.80 0.30 1",  # 5 green
        "0.70 0.20 0.90 1",  # 6 purple
        "0.20 0.90 0.90 1",  # 7 cyan
        "0.90 0.20 0.70 1",  # 8 pink
        "0.55 0.25 0.10 1",  # 9 brown
        "0.10 0.55 0.90 1",  # 10 sky blue
        "0.60 0.90 0.10 1",  # 11 lime
        "0.90 0.10 0.45 1",  # 12 magenta-red
        "0.10 0.75 0.55 1",  # 13 teal
        "0.95 0.70 0.20 1",  # 14 amber
        "0.45 0.45 0.45 1",  # 15 gray
        "0.98 0.98 0.98 1",  # 16 white
    ]

    marker_colors = [
        "0.90 0.20 0.20 0.10",
        "0.20 0.20 0.90 0.10",
        "0.90 0.90 0.20 0.10",
        "0.90 0.50 0.10 0.10",
        "0.20 0.80 0.30 0.10",
        "0.70 0.20 0.90 0.10",
        "0.20 0.90 0.90 0.10",
        "0.90 0.20 0.70 0.10",
        "0.55 0.25 0.10 0.10",
        "0.10 0.55 0.90 0.10",
        "0.60 0.90 0.10 0.10",
        "0.90 0.10 0.45 0.10",
        "0.10 0.75 0.55 0.10",
        "0.95 0.70 0.20 0.10",
        "0.45 0.45 0.45 0.10",
        "0.98 0.98 0.98 0.10",
    ]
    lines = []
    lines.append("    <!-- Objects -->")
    lines.append("")
    lines.append("    <!-- Hidden object pool: spawned dynamically via /task_spec -->")

    for i in range(1, max_tasks + 1):
        color = colors[(i - 1) % len(colors)]
        lines.append(f'    <body name="obj_task{i}" pos="0.0 0.0 -5.0">')
        lines.append(f'      <freejoint name="obj_task{i}_joint"/>')
        lines.append(f'      <geom name="obj_task{i}_geom" type="box" size="0.025 0.025 0.025"')
        lines.append(f'            rgba="{color}" mass="0.01" friction="2 0.01 0.001" condim="6"/>')
        lines.append("    </body>")
        lines.append("")

    lines.append("    <!-- Goal markers: hidden initially, shown dynamically at goal zones -->")

    for i in range(1, max_tasks + 1):
        color = marker_colors[(i - 1) % len(marker_colors)]
        lines.append(f'    <body name="goal_marker{i}" pos="0.0 0.0 -5.0">')
        lines.append(f'      <freejoint name="goal_marker{i}_joint"/>')
        lines.append(f'      <geom name="goal_marker{i}_geom" type="box" size="0.07 0.07 0.003"')
        lines.append(f'            rgba="{color}" mass="0.0001" contype="0" conaffinity="0"/>')
        lines.append("    </body>")
        lines.append("")

    return "\n".join(lines).rstrip()


def generate_actuators(total_robots: int) -> str:
    joint_classes = [
        ("Joint1", "Joint1"),
        ("Joint2", "Joint2"),
        ("Joint3", "Joint3"),
        ("Joint4", "Joint4"),
        ("Joint5", "Joint5"),
        ("Gripper", "Gripper"),
    ]

    lines = []
    lines.append("  <actuator>")
    lines.append("")

    for robot_id in range(1, total_robots + 1):
        for class_name, joint_suffix in joint_classes:
            joint_name = f"r{robot_id}_{joint_suffix}"
            lines.append(
                f'    <position class="{class_name}" name="{joint_name}" joint="{joint_name}" inheritrange="1"/>'
            )

    lines.append("  </actuator>")
    return "\n".join(lines)


def generate_contact(total_robots: int) -> str:
    lines = []
    lines.append("  <contact>")
    lines.append("")

    for robot_id in range(1, total_robots + 1):
        r = f"r{robot_id}"
        excludes = [
            (f"{r}_link0", f"{r}_link1"),
            (f"{r}_link5", f"{r}_link6"),
            (f"{r}_link5", f"{r}_link7"),
            (f"{r}_link6", f"{r}_link7"),
        ]

        for body1, body2 in excludes:
            lines.append(f'    <exclude body1="{body1}" body2="{body2}"/>')

    lines.append("  </contact>")
    return "\n".join(lines)


def generate_equality(total_robots: int) -> str:
    lines = []
    lines.append("  <equality>")

    for robot_id in range(1, total_robots + 1):
        lines.append(
            f'    <joint joint1="r{robot_id}_Gripper_mimic" '
            f'joint2="r{robot_id}_Gripper" polycoef="0 -1 0 0 0"/>'
        )

    lines.append("  </equality>")
    return "\n".join(lines)


def generate_worldbody(grid_size: int, r1_template: str) -> str:
    total_span = grid_size * CELL_SIZE
    center = total_span / 2.0
    floor_half = max(2.0, total_span / 2.0 + 0.4)

    lines = []
    lines.append("  <worldbody>")
    lines.append("    <!-- Lights -->")
    lines.append(
        f'    <light pos="{center:.3f} {center:.3f} 2.0" dir="0 0 -1" '
        'directional="true" castshadow="false" diffuse="0.5 0.5 0.5"/>'
    )
    lines.append(
        f'    <light pos="{center:.3f} {center:.3f} 1.0" dir="0 0 -1" '
        'diffuse="0.3 0.3 0.3" specular="0.1 0.1 0.1"/>'
    )
    lines.append("")
    lines.append("    <!-- Ground plane -->")
    lines.append(
        f'    <geom name="floor" size="{floor_half:.3f} {floor_half:.3f} 0.05" '
        'type="plane" rgba="0.4 0.45 0.5 1"/>'
    )
    lines.append("")
    lines.append(generate_grid_lines(grid_size))
    lines.append("")
    lines.append(generate_zones(grid_size))
    lines.append("")
    lines.append(generate_robots(grid_size, r1_template))
    lines.append("")
    lines.append(generate_objects_and_markers(max_tasks=MAX_TASKS))
    lines.append("")
    lines.append("  </worldbody>")

    return "\n".join(lines)


def patch_statistic(prefix: str, grid_size: int) -> str:
    total_span = grid_size * CELL_SIZE
    center = total_span / 2.0
    extent = max(0.8, total_span / 2.0)

    return re.sub(
        r'<statistic center="[^"]+" extent="[^"]+"\s*/>',
        f'<statistic center="{center:.3f} {center:.3f} 0.15" extent="{extent:.3f}"/>',
        prefix,
        count=1,
    )


def generate_scene(template_path: Path, output_path: Path, grid_size: int) -> None:
    if grid_size < 2:
        raise ValueError("grid-size must be at least 2.")

    xml = template_path.read_text(encoding="utf-8")

    prefix = extract_prefix(xml)
    prefix = patch_statistic(prefix, grid_size)

    r1_template = extract_r1_body(xml)

    total_robots = (grid_size - 1) ** 2

    parts = [
        prefix.rstrip(),
        "",
        generate_worldbody(grid_size, r1_template),
        "",
        generate_actuators(total_robots),
        "",
        generate_contact(total_robots),
        "",
        generate_equality(total_robots),
        "",
        "</mujoco>",
        "",
    ]

    output = "\n".join(parts)
    output_path.write_text(output, encoding="utf-8")

    print(f"[OK] Generated: {output_path}")
    print(f"     GRID_SIZE={grid_size}")
    print(f"     zones=1~{grid_size * grid_size}")
    print(f"     robots=1~{total_robots}")
    print(f"     objects=1~{MAX_TASKS}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--grid-size", type=int, required=True)
    parser.add_argument("--template", default="multi_robot_scene_4x4_backup.xml")
    parser.add_argument("--output", default="multi_robot_scene.xml")

    args = parser.parse_args()

    template_path = Path(args.template).expanduser()
    output_path = Path(args.output).expanduser()

    if not template_path.exists():
        raise FileNotFoundError(f"Template not found: {template_path}")

    generate_scene(
        template_path=template_path,
        output_path=output_path,
        grid_size=args.grid_size,
    )


if __name__ == "__main__":
    main()
