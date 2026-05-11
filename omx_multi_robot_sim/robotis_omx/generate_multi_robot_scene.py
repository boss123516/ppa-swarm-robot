#!/usr/bin/env python3
from __future__ import annotations

import argparse
import colorsys
import re
from pathlib import Path

CELL_SIZE = 0.4
ZONE_HALF_SIZE = 0.1980
MAX_TASKS = 64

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


def distinct_rgba(index: int, alpha: float = 1.0) -> str:
    hue = ((index - 1) * 0.61803398875) % 1.0
    r, g, b = colorsys.hsv_to_rgb(hue, 0.78, 0.95)
    return f"{r:.2f} {g:.2f} {b:.2f} {alpha:.2f}"


def generate_grid_lines(grid_size: int) -> str:
    total_span = grid_size * CELL_SIZE
    center = total_span / 2.0
    half = total_span / 2.0
    lines = ["    <!-- Grid lines -->"]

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


def robot_adjacent_zones(robot_id: int, grid_size: int) -> list[int]:
    robot_grid_size = grid_size - 1
    idx = robot_id - 1
    row = idx // robot_grid_size
    col = idx % robot_grid_size
    top_left = row * grid_size + col + 1
    return [top_left, top_left + 1, top_left + grid_size, top_left + grid_size + 1]


def generate_zones(grid_size: int) -> str:
    lines = ["    <!-- Zone labels -->"]
    total_zones = grid_size * grid_size

    for zone_id in range(1, total_zones + 1):
        x, y = zone_center(zone_id, grid_size)
        row = (zone_id - 1) // grid_size
        col = (zone_id - 1) % grid_size
        rgba = "0.75 0.82 0.90 1" if (row + col) % 2 == 0 else "0.55 0.65 0.78 1"
        lines.extend([
            "",
            f"    <!-- Zone {zone_id} -->",
            f'    <geom name="zone_{zone_id}" type="box" size="{ZONE_HALF_SIZE:.4f} {ZONE_HALF_SIZE:.4f} 0.001"',
            f'          pos="{x:.3f} {y:.3f} 0.001" rgba="{rgba}" contype="0" conaffinity="0"/>',
            f'    <site name="zone_{zone_id}_label" type="sphere" size="0.001"',
            f'          pos="{x:.3f} {y:.3f} 0.002" rgba="0 0 0 0"/>',
        ])
    return "\n".join(lines)


def generate_robots(grid_size: int, r1_template: str) -> str:
    total_robots = (grid_size - 1) ** 2
    lines = ["    <!-- Robots -->"]

    for robot_id in range(1, total_robots + 1):
        x, y = robot_center(robot_id, grid_size)
        zones = robot_adjacent_zones(robot_id, grid_size)
        lines.extend([
            "",
            f"    <!-- OMX Robot {robot_id} at ({x:.2f}, {y:.2f}), zones={zones} -->",
            replace_robot_id(r1_template, robot_id, x, y),
        ])
    return "\n".join(lines)


def generate_objects_and_markers(max_tasks: int = MAX_TASKS) -> str:
    """
    Hidden task object pool + goal marker pool 생성.

    9x9 기준:
        max_tasks=64 권장
    """

    # 64개 고대비 색상 팔레트.
    # obj_task는 alpha=1.0, goal_marker는 같은 RGB에 alpha만 낮춰서 사용.
    colors = [
        "1.00 0.00 0.00 1",  # red
        "0.00 0.20 1.00 1",  # blue
        "1.00 0.85 0.00 1",  # yellow
        "1.00 0.45 0.00 1",  # orange
        "0.00 0.80 0.20 1",  # green
        "0.60 0.00 1.00 1",  # purple
        "0.00 0.90 0.90 1",  # cyan
        "1.00 0.00 0.65 1",  # pink
        "0.55 0.25 0.05 1",  # brown
        "0.05 0.05 0.05 1",  # black

        "0.90 0.00 0.25 1",
        "0.20 0.60 1.00 1",
        "0.95 1.00 0.00 1",
        "0.80 0.30 0.00 1",
        "0.00 0.45 0.10 1",
        "0.35 0.00 0.75 1",
        "0.00 0.55 0.55 1",
        "0.80 0.00 0.45 1",
        "0.40 0.15 0.00 1",
        "0.50 0.50 0.50 1",

        "1.00 0.35 0.35 1",
        "0.35 0.50 1.00 1",
        "1.00 0.95 0.35 1",
        "1.00 0.65 0.20 1",
        "0.30 1.00 0.30 1",
        "0.75 0.35 1.00 1",
        "0.35 1.00 1.00 1",
        "1.00 0.35 0.80 1",
        "0.70 0.40 0.15 1",
        "0.20 0.20 0.20 1",

        "0.65 0.00 0.00 1",
        "0.00 0.00 0.65 1",
        "0.65 0.55 0.00 1",
        "0.65 0.25 0.00 1",
        "0.00 0.55 0.00 1",
        "0.35 0.00 0.55 1",
        "0.00 0.60 0.70 1",
        "0.70 0.00 0.35 1",
        "0.30 0.10 0.00 1",
        "0.75 0.75 0.75 1",

        "1.00 0.15 0.15 1",
        "0.15 0.35 1.00 1",
        "0.90 0.75 0.10 1",
        "0.95 0.35 0.05 1",
        "0.05 0.95 0.25 1",
        "0.55 0.15 0.95 1",
        "0.10 0.75 0.95 1",
        "0.95 0.10 0.55 1",
        "0.45 0.20 0.10 1",
        "0.10 0.10 0.10 1",

        "0.85 0.20 0.00 1",
        "0.00 0.25 0.85 1",
        "0.85 0.85 0.00 1",
        "0.85 0.50 0.00 1",
        "0.00 0.70 0.35 1",
        "0.50 0.00 0.85 1",
        "0.00 0.80 0.80 1",
        "0.85 0.00 0.70 1",
        "0.55 0.30 0.15 1",
        "0.90 0.90 0.90 1",

        "1.00 0.50 0.50 1",
        "0.50 0.65 1.00 1",
        "1.00 1.00 0.50 1",
        "1.00 0.75 0.35 1",
    ]

    lines = []
    lines.append("    <!-- Objects -->")
    lines.append("")
    lines.append("    <!-- Hidden object pool: spawned dynamically via /task_spec -->")

    # obj_task 생성
    for i in range(1, max_tasks + 1):
        color = colors[(i - 1) % len(colors)]

        lines.append(f'    <body name="obj_task{i}" pos="0.0 0.0 -5.0">')
        lines.append(f'      <freejoint name="obj_task{i}_joint"/>')
        lines.append(f'      <geom name="obj_task{i}_geom" type="box" size="0.025 0.025 0.025"')
        lines.append(f'            rgba="{color}" mass="0.01" friction="2 0.01 0.001" condim="6"/>')
        lines.append("    </body>")
        lines.append("")

    lines.append("    <!-- Goal markers: hidden initially, shown dynamically at goal zones -->")

    # goal_marker 생성
    # marker는 큐브와 같은 RGB를 쓰되, alpha를 낮추고 크기를 줄여서 타일을 덜 덮게 함.
    marker_alpha = "0.16"

    for i in range(1, max_tasks + 1):
        base = colors[(i - 1) % len(colors)].split()
        marker_color = f"{base[0]} {base[1]} {base[2]} {marker_alpha}"

        lines.append(f'    <body name="goal_marker{i}" pos="0.0 0.0 -5.0">')
        lines.append(f'      <freejoint name="goal_marker{i}_joint"/>')
        lines.append(f'      <geom name="goal_marker{i}_geom" type="box" size="0.045 0.045 0.003"')
        lines.append(f'            rgba="{marker_color}" mass="0.0001" contype="0" conaffinity="0"/>')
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
    lines = ["  <actuator>", ""]
    for robot_id in range(1, total_robots + 1):
        for class_name, joint_suffix in joint_classes:
            joint_name = f"r{robot_id}_{joint_suffix}"
            lines.append(
                f'    <position class="{class_name}" name="{joint_name}" joint="{joint_name}" inheritrange="1"/>'
            )
    lines.append("  </actuator>")
    return "\n".join(lines)


def generate_contact(total_robots: int) -> str:
    lines = ["  <contact>", ""]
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
    lines = ["  <equality>"]
    for robot_id in range(1, total_robots + 1):
        lines.append(
            f'    <joint joint1="r{robot_id}_Gripper_mimic" '
            f'joint2="r{robot_id}_Gripper" polycoef="0 -1 0 0 0"/>'
        )
    lines.append("  </equality>")
    return "\n".join(lines)


def generate_worldbody(grid_size: int, r1_template: str, max_tasks: int) -> str:
    total_span = grid_size * CELL_SIZE
    center = total_span / 2.0
    floor_half = max(2.0, total_span / 2.0 + 0.4)
    lines = [
        "  <worldbody>",
        "    <!-- Lights -->",
        f'    <light pos="{center:.3f} {center:.3f} 2.0" dir="0 0 -1" directional="true" castshadow="false" diffuse="0.5 0.5 0.5"/>',
        f'    <light pos="{center:.3f} {center:.3f} 1.0" dir="0 0 -1" diffuse="0.3 0.3 0.3" specular="0.1 0.1 0.1"/>',
        "",
        "    <!-- Ground plane -->",
        f'    <geom name="floor" size="{floor_half:.3f} {floor_half:.3f} 0.05" type="plane" rgba="0.4 0.45 0.5 1"/>',
        "",
        generate_grid_lines(grid_size),
        "",
        generate_zones(grid_size),
        "",
        generate_robots(grid_size, r1_template),
        "",
        generate_objects_and_markers(max_tasks=max_tasks),
        "",
        "  </worldbody>",
    ]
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


def generate_scene(template_path: Path, output_path: Path, grid_size: int, max_tasks: int | None) -> None:
    if grid_size < 2:
        raise ValueError("grid-size must be at least 2.")

    total_zones = grid_size * grid_size
    total_robots = (grid_size - 1) ** 2

    if max_tasks is None:
        max_tasks = total_robots
    if max_tasks < 1:
        raise ValueError("max-tasks must be at least 1.")

    xml = template_path.read_text(encoding="utf-8")
    prefix = patch_statistic(extract_prefix(xml), grid_size)
    r1_template = extract_r1_body(xml)

    parts = [
        prefix.rstrip(),
        "",
        generate_worldbody(grid_size, r1_template, max_tasks=max_tasks),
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
    output_path.write_text("\n".join(parts), encoding="utf-8")

    print(f"[OK] Generated: {output_path}")
    print(f"     GRID_SIZE={grid_size}")
    print(f"     zones=1~{total_zones} ({total_zones})")
    print(f"     robots=1~{total_robots} ({total_robots})")
    print(f"     actuators={total_robots * 6}")
    print(f"     contact_excludes={total_robots * 4}")
    print(f"     equality_constraints={total_robots}")
    print(f"     objects=1~{max_tasks} ({max_tasks})")
    print(f"     goal_markers=1~{max_tasks} ({max_tasks})")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--grid-size", type=int, required=True)
    parser.add_argument("--template", default="multi_robot_scene_4x4_backup.xml")
    parser.add_argument("--output", default=None)
    parser.add_argument(
        "--max-tasks",
        type=int,
        default=None,
        help="Number of obj_task/goal_marker bodies. Defaults to total robots.",
    )
    args = parser.parse_args()

    template_path = Path(args.template).expanduser()
    output_path = Path(args.output or f"multi_robot_scene_{args.grid_size}x{args.grid_size}.xml").expanduser()

    if not template_path.exists():
        raise FileNotFoundError(f"Template not found: {template_path}")

    generate_scene(
        template_path=template_path,
        output_path=output_path,
        grid_size=args.grid_size,
        max_tasks=args.max_tasks,
    )


if __name__ == "__main__":
    main()