"""
Base configuration for the shared OMX global plan generator workspace.

Grid convention:
    - GRID_SIZE = d
    - zones are arranged as a d x d grid
    - robots are arranged as a (d - 1) x (d - 1) grid
    - each robot can reach the 2x2 zone block around its base

Examples:
    GRID_SIZE = 4
        TOTAL_ZONES = 16
        TOTAL_ROBOTS = 9

    GRID_SIZE = 5
        TOTAL_ZONES = 25
        TOTAL_ROBOTS = 16

    GRID_SIZE = 6
        TOTAL_ZONES = 36
        TOTAL_ROBOTS = 25

    GRID_SIZE = 7
        TOTAL_ZONES = 49
        TOTAL_ROBOTS = 36
"""

from __future__ import annotations

import os
from dotenv import load_dotenv

load_dotenv()


# ---------------------------------------------------------------------
# Project / LLM
# ---------------------------------------------------------------------
PROJECT_NAME = "global_plan_generator"

ANTHROPIC_API_KEY = os.getenv("ANTHROPIC_API_KEY", "")

# Note:
# Existing code uses GLOBAL_PLAN_LLM_MODEL.
# Keep this env name for backward compatibility.
LLM_MODEL = os.getenv("GLOBAL_PLAN_LLM_MODEL", "claude-sonnet-4-20250514")


# ---------------------------------------------------------------------
# Grid configuration
# ---------------------------------------------------------------------
def _read_grid_size() -> int:
    """
    Read grid size from environment.

    Preferred env:
        OMX_GRID_SIZE

    Backward-compatible env:
        GRID_SIZE

    Default:
        4
    """
    raw = os.getenv("OMX_GRID_SIZE") or os.getenv("GRID_SIZE") or "4"

    try:
        grid_size = int(raw)
    except ValueError as exc:
        raise ValueError(
            f"Invalid GRID_SIZE/OMX_GRID_SIZE value: {raw}. "
            "It must be an integer such as 4, 5, 6, or 7."
        ) from exc

    if grid_size < 2:
        raise ValueError("GRID_SIZE must be at least 2.")

    return grid_size


GRID_SIZE = _read_grid_size()

TOTAL_ZONES = GRID_SIZE * GRID_SIZE
TOTAL_ROBOTS = (GRID_SIZE - 1) * (GRID_SIZE - 1)


# ---------------------------------------------------------------------
# Grid utility
# ---------------------------------------------------------------------
def rc_to_zone(row: int, col: int, grid_size: int | None = None) -> int:
    """
    Convert row/col to zone id.

    Row-major numbering:
        4x4 example:
            row 0:  1  2  3  4
            row 1:  5  6  7  8
            row 2:  9 10 11 12
            row 3: 13 14 15 16
    """
    d = grid_size or GRID_SIZE

    if row < 0 or row >= d:
        raise ValueError(f"row out of range: row={row}, grid_size={d}")

    if col < 0 or col >= d:
        raise ValueError(f"col out of range: col={col}, grid_size={d}")

    return row * d + col + 1


def zone_to_rc(zone: int, grid_size: int | None = None) -> tuple[int, int]:
    """
    Convert zone id to row/col.
    """
    d = grid_size or GRID_SIZE
    max_zone = d * d

    if zone < 1 or zone > max_zone:
        raise ValueError(f"zone out of range: zone={zone}, valid=1~{max_zone}")

    row = (zone - 1) // d
    col = (zone - 1) % d

    return row, col


def build_adjacent_zones(grid_size: int | None = None) -> dict[int, list[int]]:
    """
    Build reachable zones for every robot.

    d x d zones:
        robot count = (d - 1)^2

    Each robot covers a 2x2 zone block.

    4x4 example:
        R1: [1, 2, 5, 6]
        R2: [2, 3, 6, 7]
        R3: [3, 4, 7, 8]
        R4: [5, 6, 9, 10]
        ...
        R9: [11, 12, 15, 16]
    """
    d = grid_size or GRID_SIZE
    adjacent: dict[int, list[int]] = {}

    robot_id = 1

    for row in range(d - 1):
        for col in range(d - 1):
            adjacent[robot_id] = [
                rc_to_zone(row, col, d),
                rc_to_zone(row, col + 1, d),
                rc_to_zone(row + 1, col, d),
                rc_to_zone(row + 1, col + 1, d),
            ]
            robot_id += 1

    return adjacent


ADJACENT_ZONES = build_adjacent_zones(GRID_SIZE)


def get_reachable_zones(robot_id: int, grid_size: int | None = None) -> list[int]:
    """
    Return reachable zones for a robot.
    """
    d = grid_size or GRID_SIZE
    total_robots = (d - 1) * (d - 1)

    if robot_id < 1 or robot_id > total_robots:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{total_robots} for GRID_SIZE={d}"
        )

    return build_adjacent_zones(d)[robot_id]


def manhattan_distance(zone_a: int, zone_b: int, grid_size: int | None = None) -> int:
    """
    Manhattan distance between two zones.
    """
    d = grid_size or GRID_SIZE

    ar, ac = zone_to_rc(zone_a, d)
    br, bc = zone_to_rc(zone_b, d)

    return abs(ar - br) + abs(ac - bc)


def describe_grid() -> str:
    """
    Human-readable grid summary.
    """
    return (
        f"GRID_SIZE={GRID_SIZE}, "
        f"TOTAL_ZONES={TOTAL_ZONES}, "
        f"TOTAL_ROBOTS={TOTAL_ROBOTS}"
    )


if __name__ == "__main__":
    print(describe_grid())
    print("ADJACENT_ZONES:")
    for robot_id, zones in ADJACENT_ZONES.items():
        print(f"  R{robot_id}: {zones}")