from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Optional, Tuple
import math

import pygame

Vec2 = Tuple[float, float]
Cell = Tuple[int, int]

BACKGROUND = (219, 232, 243)
BOARD_BG = (250, 250, 248)
GRID_LINE = (178, 181, 185)
TEXT = (42, 48, 54)
ARM_LINE = (151, 199, 255)
ARM_BUSY = (99, 157, 255)
TIP = (58, 108, 180)
PIT_COLOR = (80, 60, 50)


def build_item_styles(grid_size: int) -> Dict[str, Dict[str, Any]]:
    if grid_size < 3:
        raise ValueError("grid_size must be at least 3")

    return {
        "purple_box": {
            "color": (167, 139, 179),
            "start": (0, 0),
            "goal": (3, 3),
            "label": "PURPLE",
        },
        "orange_box": {
            "color": (178, 132, 88),
            "start": (0, 3),
            "goal": (3, 0),
            "label": "ORANGE",
        },
        # Dummy — goal 없음 (아무 셀에 치워도 됨)
        "dummy0": {
            "color": (120, 100, 80),
            "start": (1, 1),
            "goal": None,
            "label": "DUMMY",
        },
    }


def build_static_obstacles(grid_size: int) -> list:
    if grid_size < 3:
        raise ValueError("grid_size must be at least 3")

    return []


@dataclass
class Item:
    item_id: str
    color: Tuple[int, int, int]
    label: str
    goal_cell: Optional[Cell]   # None이면 goal 없음 (rock 등)
    cell: Optional[Cell] = None
    held_by: Optional[str] = None


@dataclass
class StaticObstacle:
    #로봇 arm이 reach 불가
    cell: Cell
    label: str = "PIT"


@dataclass
class RobotAnimation:
    command_id: int
    kind: str
    duration: float
    start: Vec2
    end: Vec2
    cell: Optional[Cell] = None
    item_id: Optional[str] = None
    elapsed: float = 0.0
    executed: bool = False


@dataclass
class RobotArm:
    robot_id: str
    anchor: Vec2
    icon_pos: Vec2
    tip_pos: Vec2
    last_cell: Optional[Cell] = None
    holding_item_id: Optional[str] = None
    active: Optional[RobotAnimation] = None


class CommandState:
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class GridWorld:
    def __init__(self, robot_asset_path: str | Path, grid_size: int = 3):
        if grid_size < 3:
            raise ValueError("grid_size must be at least 3")

        self.window_size = (740, 740)
        self.board_rect = pygame.Rect(30, 30, 680, 680)
        self.grid_rect = pygame.Rect(80, 80, 560, 560)

        self.grid_size = int(grid_size)
        self.cell_size = self.grid_rect.width / self.grid_size
        self.reach_radius = self.cell_size * 1.0

        self.robot_icon = self._load_robot_icon(robot_asset_path)
        self.small_font = pygame.font.Font(None, 22)

        self.command_counter = 0
        self.command_states: Dict[int, str] = {}
        self.sim_time = 0.0
        self.last_error = ""
        self.status_message = "Ready"

        self.items: Dict[str, Item] = {}
        self.robots: Dict[str, RobotArm] = {}
        self.static_obstacles: Dict[Cell, StaticObstacle] = {}

        self.item_styles = build_item_styles(self.grid_size)
        self.obstacle_config = build_static_obstacles(self.grid_size)

        self._create_robots()
        self.reset_scene()

    def _load_robot_icon(self, asset_path: str | Path) -> pygame.Surface:
        surface = pygame.image.load(str(asset_path))
        if pygame.display.get_surface() is not None:
            surface = surface.convert_alpha()
        surface.set_colorkey((255, 255, 255))
        return pygame.transform.smoothscale(surface, (74, 94))

    def _create_robots(self) -> None:
        self.robots.clear()
        idx = 0
        for vy in range(1, self.grid_size):
            for vx in range(1, self.grid_size):
                robot_id = f"R{idx}"
                anchor = self.vertex_to_screen(vx, vy)
                icon_y_offset = 18 if anchor[1] <= self.grid_rect.top + 1 else 12
                icon_pos = (anchor[0], anchor[1] + icon_y_offset)
                self.robots[robot_id] = RobotArm(
                    robot_id=robot_id,
                    anchor=anchor,
                    icon_pos=icon_pos,
                    tip_pos=anchor,
                )
                idx += 1

    def reset_scene(self) -> None:
        self.command_counter = 0
        self.command_states.clear()
        self.sim_time = 0.0
        self.last_error = ""
        self.status_message = "Scene reset"
        self.items.clear()
        self.static_obstacles.clear()

        for item_id, style in self.item_styles.items():
            self.items[item_id] = Item(
                item_id=item_id,
                color=style["color"],
                label=style["label"],
                goal_cell=style["goal"],
                cell=style["start"],
            )

        for obs in self.obstacle_config:
            self.add_static_obstacle(obs["cell"], obs.get("label", "PIT"))

        for robot in self.robots.values():
            robot.tip_pos = robot.anchor
            robot.last_cell = None
            robot.holding_item_id = None
            robot.active = None

    def add_static_obstacle(self, cell: Cell, label: str = "PIT") -> None:
        if not self.is_valid_cell(cell):
            raise ValueError(f"Cell out of range: {cell}")
        self.static_obstacles[cell] = StaticObstacle(cell=cell, label=label)

    def remove_static_obstacle(self, cell: Cell) -> None:
        self.static_obstacles.pop(cell, None)

    def is_cell_passable(self, cell: Cell) -> bool:
        return cell not in self.static_obstacles


    def vertex_to_screen(self, vx: int, vy: int) -> Vec2:
        return (
            self.grid_rect.left + vx * self.cell_size,
            self.grid_rect.top + vy * self.cell_size,
        )

    def cell_center(self, cell: Cell) -> Vec2:
        row, col = cell
        return (
            self.grid_rect.left + col * self.cell_size + self.cell_size / 2,
            self.grid_rect.top + row * self.cell_size + self.cell_size / 2,
        )

    def cell_rect(self, cell: Cell) -> pygame.Rect:
        row, col = cell
        x = int(self.grid_rect.left + col * self.cell_size)
        y = int(self.grid_rect.top + row * self.cell_size)
        return pygame.Rect(x, y, int(self.cell_size), int(self.cell_size))

    def is_valid_cell(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.grid_size and 0 <= col < self.grid_size

    def cell_label(self, cell: Optional[Cell]) -> str:
        if cell is None:
            return "held"
        row, col = cell
        return f"{row},{col}"

    def parse_robot_id(self, value: str | int) -> str:
        if isinstance(value, int):
            return f"R{value}"
        text = str(value).strip()
        if text.isdigit():
            return f"R{text}"
        return text.upper()

    def parse_cell_id(self, value: Any) -> Cell:
        if isinstance(value, tuple) and len(value) == 2:
            cell = (int(value[0]), int(value[1]))
            if not self.is_valid_cell(cell):
                raise ValueError(f"Cell out of range for {self.grid_size}x{self.grid_size}: {cell}")
            return cell

        text = str(value).strip().lower().replace(" ", "")

        if text.isdigit():
            idx = int(text)
            max_idx = self.grid_size * self.grid_size - 1
            if 0 <= idx <= max_idx:
                cell = (idx // self.grid_size, idx % self.grid_size)
                if self.is_valid_cell(cell):
                    return cell

        if "," in text:
            row_s, col_s = text.split(",", 1)
            cell = (int(row_s), int(col_s))
            if not self.is_valid_cell(cell):
                raise ValueError(f"Cell out of range for {self.grid_size}x{self.grid_size}: {cell}")
            return cell

        if text.startswith("r") and "c" in text:
            row_s, col_s = text[1:].split("c", 1)
            cell = (int(row_s), int(col_s))
            if not self.is_valid_cell(cell):
                raise ValueError(f"Cell out of range for {self.grid_size}x{self.grid_size}: {cell}")
            return cell

        raise ValueError(f"Invalid cell id: {value}")

    def _new_command(self) -> int:
        self.command_counter += 1
        self.command_states[self.command_counter] = CommandState.RUNNING
        return self.command_counter

    def command_status(self, command_id: int) -> str:
        return self.command_states.get(command_id, CommandState.FAILURE)

    def command_progress(self, command_id: int) -> float:
        for robot in self.robots.values():
            animation = robot.active
            if animation and animation.command_id == command_id:
                return max(0.0, min(animation.elapsed / animation.duration, 1.0))
        return 1.0 if self.command_states.get(command_id) == CommandState.SUCCESS else 0.0

    def cancel_robot_goal(self, robot_id: str | int) -> None:
        robot = self.robots.get(self.parse_robot_id(robot_id))
        if robot is None or robot.active is None:
            return
        robot.active = None
        robot.tip_pos = robot.anchor
        robot.last_cell = None
        self.status_message = f"{robot.robot_id} goal cancelled"

    def queue_reach(self, robot_id: str | int, cell_id: str | int | Cell) -> Optional[int]:
        robot = self.robots.get(self.parse_robot_id(robot_id))
        if robot is None:
            self.last_error = f"Unknown robot: {robot_id}"
            return None
        if robot.active is not None:
            self.last_error = f"{robot.robot_id} is busy"
            return None

        try:
            cell = self.parse_cell_id(cell_id)
        except Exception as exc:
            self.last_error = str(exc)
            return None

        if not self.robot_can_reach(robot.robot_id, cell):
            self.last_error = f"{robot.robot_id} cannot reach cell {self.cell_label(cell)}"
            return None

        if not self.is_cell_passable(cell):
            self.last_error = f"Cell {self.cell_label(cell)} is a pit — unreachable"
            return None

        command_id = self._new_command()
        robot.active = RobotAnimation(
            command_id=command_id,
            kind="reach",
            duration=1.0,
            start=robot.tip_pos,
            end=self.cell_center(cell),
            cell=cell,
        )
        self.status_message = f"{robot.robot_id} -> reach {self.cell_label(cell)}"
        return command_id

    def queue_pick(self, robot_id: str | int) -> Optional[int]:
        robot = self.robots.get(self.parse_robot_id(robot_id))
        if robot is None:
            self.last_error = f"Unknown robot: {robot_id}"
            return None
        if robot.active is not None:
            self.last_error = f"{robot.robot_id} is busy"
            return None
        if robot.holding_item_id is not None:
            self.last_error = f"{robot.robot_id} is already holding {robot.holding_item_id}"
            return None
        if robot.last_cell is None:
            self.last_error = f"{robot.robot_id} has no target cell. Run Reach first."
            return None

        target_item = self.item_in_cell(robot.last_cell)
        if target_item is None:
            self.last_error = f"No pickable item at {self.cell_label(robot.last_cell)}"
            return None

        command_id = self._new_command()
        robot.active = RobotAnimation(
            command_id=command_id,
            kind="pick",
            duration=1.0,
            start=robot.tip_pos,
            end=robot.tip_pos,
            cell=robot.last_cell,
            item_id=target_item.item_id,
        )
        self.status_message = f"{robot.robot_id} -> pick {target_item.item_id}"
        return command_id

    def queue_place(self, robot_id: str | int) -> Optional[int]:
        robot = self.robots.get(self.parse_robot_id(robot_id))
        if robot is None:
            self.last_error = f"Unknown robot: {robot_id}"
            return None
        if robot.active is not None:
            self.last_error = f"{robot.robot_id} is busy"
            return None
        if robot.holding_item_id is None:
            self.last_error = f"{robot.robot_id} is not holding anything"
            return None
        if robot.last_cell is None:
            self.last_error = f"{robot.robot_id} has no last reach cell"
            return None

        blocking_item = self.item_in_cell(robot.last_cell)
        if blocking_item is not None and blocking_item.item_id != robot.holding_item_id:
            self.last_error = f"Cell {self.cell_label(robot.last_cell)} is occupied by {blocking_item.item_id}"
            return None

        command_id = self._new_command()
        robot.active = RobotAnimation(
            command_id=command_id,
            kind="place",
            duration=1.0,
            start=robot.tip_pos,
            end=robot.tip_pos,
            cell=robot.last_cell,
            item_id=robot.holding_item_id,
        )
        self.status_message = f"{robot.robot_id} -> place {robot.holding_item_id}"
        return command_id

    def robot_can_reach(self, robot_id: str | int, cell: Cell) -> bool:
        robot = self.robots[self.parse_robot_id(robot_id)]
        return math.dist(robot.anchor, self.cell_center(cell)) <= self.reach_radius

    def item_in_cell(self, cell: Cell) -> Optional[Item]:
        for item in self.items.values():
            if item.cell == cell and item.held_by is None:
                return item
        return None

    def goal_match_count(self) -> int:
        # goal_cell이 있는 아이템(box)만 체크. rock은 제외.
        return sum(
            1 for item in self.items.values()
            if item.goal_cell is not None and item.cell == item.goal_cell
        )

    def goal_total_count(self) -> int:
        return sum(1 for item in self.items.values() if item.goal_cell is not None)

    def all_goals_satisfied(self) -> bool:
        return self.goal_match_count() == self.goal_total_count()

    def collision_flags(self) -> Dict[str, bool]:
        flags = {robot_id: False for robot_id in self.robots}
        robot_ids = list(self.robots.keys())

        for i, a_id in enumerate(robot_ids):
            for b_id in robot_ids[i + 1:]:
                a = self.robots[a_id]
                b = self.robots[b_id]

                if a.tip_pos == a.anchor or b.tip_pos == b.anchor:
                    continue

                if self._segments_intersect(a.anchor, a.tip_pos, b.anchor, b.tip_pos):
                    flags[a_id] = True
                    flags[b_id] = True
                    continue

                if math.dist(a.tip_pos, b.tip_pos) < 18.0:
                    flags[a_id] = True
                    flags[b_id] = True

        return flags

    def state_snapshot(self) -> Dict[str, Any]:
        boxes = {}
        for item in self.items.values():
            boxes[item.item_id] = {
                "cell": None if item.cell is None else self.cell_label(item.cell),
                "held_by": item.held_by,
                "goal_cell": self.cell_label(item.goal_cell) if item.goal_cell is not None else None,
            }

        robot_holding = {
            robot.robot_id: (robot.holding_item_id or "empty")
            for robot in self.robots.values()
        }

        robot_reachable = {}
        for robot in self.robots.values():
            cells = []
            for r in range(self.grid_size):
                for c in range(self.grid_size):
                    if self.robot_can_reach(robot.robot_id, (r, c)):
                        cells.append(self.cell_label((r, c)))
            robot_reachable[robot.robot_id] = cells

        robot_at = {
            robot.robot_id: (self.cell_label(robot.last_cell) if robot.last_cell else "home")
            for robot in self.robots.values()
        }

        return {
            "boxes": boxes,
            "robot_holding": robot_holding,
            "robot_at": robot_at,
            "robot_reachable": robot_reachable,
            "collisions": self.collision_flags(),
            "goals_satisfied": f"{self.goal_match_count()}/{self.goal_total_count()}",
            "all_goals_satisfied": self.all_goals_satisfied(),
            "status_message": self.status_message,
            "sim_time": round(self.sim_time, 3),
            "grid_size": self.grid_size,
            "static_obstacles": [
                {"cell": self.cell_label(cell), "label": obs.label}
                for cell, obs in self.static_obstacles.items()
            ],
        }


    def update(self, dt: float) -> None:
        self.sim_time += dt

        for robot in self.robots.values():
            animation = robot.active
            if animation is None:
                continue

            animation.elapsed += dt
            t = min(animation.elapsed / animation.duration, 1.0)
            eased = self._smoothstep(t)

            if animation.kind == "reach":
                robot.tip_pos = self._lerp(animation.start, animation.end, eased)
                if t >= 1.0:
                    robot.tip_pos = animation.end
                    robot.last_cell = animation.cell
                    self.command_states[animation.command_id] = CommandState.SUCCESS
                    robot.active = None

            elif animation.kind == "pick":
                robot.tip_pos = self._pick_pose(robot.anchor, animation.start, eased)
                if not animation.executed and t >= 0.5:
                    item = self.items[animation.item_id]
                    item.held_by = robot.robot_id
                    item.cell = None
                    robot.holding_item_id = item.item_id
                    animation.executed = True
                if t >= 1.0:
                    robot.tip_pos = robot.anchor
                    robot.last_cell = None
                    self.command_states[animation.command_id] = CommandState.SUCCESS
                    robot.active = None

            elif animation.kind == "place":
                robot.tip_pos = self._pick_pose(robot.anchor, animation.start, eased)
                if not animation.executed and t >= 0.5:
                    item = self.items[animation.item_id]
                    item.held_by = None
                    item.cell = robot.last_cell
                    robot.holding_item_id = None
                    animation.executed = True
                if t >= 1.0:
                    robot.tip_pos = robot.anchor
                    robot.last_cell = None
                    self.command_states[animation.command_id] = CommandState.SUCCESS
                    robot.active = None

    def draw(self, surface: pygame.Surface) -> None:
        surface.fill(BACKGROUND)
        pygame.draw.rect(surface, BOARD_BG, self.board_rect, border_radius=10)
        pygame.draw.rect(surface, GRID_LINE, self.grid_rect, width=3)

        for i in range(1, self.grid_size):
            x = self.grid_rect.left + i * self.cell_size
            y = self.grid_rect.top + i * self.cell_size
            pygame.draw.line(surface, GRID_LINE, (x, self.grid_rect.top), (x, self.grid_rect.bottom), 2)
            pygame.draw.line(surface, GRID_LINE, (self.grid_rect.left, y), (self.grid_rect.right, y), 2)

        for obs in self.static_obstacles.values():
            self._draw_static_obstacle(surface, obs)

        for item in self.items.values():
            if item.goal_cell is not None:
                self._draw_goal_marker(surface, item)

        for robot in self.robots.values():
            self._draw_robot_reach(surface, robot)

        for item in self.items.values():
            if item.cell is not None:
                self._draw_item(surface, item, self.cell_center(item.cell))

        for robot in self.robots.values():
            if robot.holding_item_id:
                held = self.items[robot.holding_item_id]
                self._draw_item(surface, held, robot.tip_pos)

        for robot in self.robots.values():
            self._draw_robot(surface, robot)

    def _draw_static_obstacle(self, surface: pygame.Surface, obs: StaticObstacle) -> None:
        rect = self.cell_rect(obs.cell)
        pygame.draw.rect(surface, PIT_COLOR, rect)
        pygame.draw.rect(surface, (40, 28, 22), rect, 3)
        label_surf = self.small_font.render(obs.label, True, (200, 180, 160))
        surface.blit(label_surf, label_surf.get_rect(center=rect.center))

    def _draw_goal_marker(self, surface: pygame.Surface, item: Item) -> None:
        cell_center = self.cell_center(item.goal_cell)
        marker = pygame.Surface((90, 90), pygame.SRCALPHA)
        cx, cy = 45, 45

        pygame.draw.circle(marker, (*item.color, 50), (cx, cy), 32)
        pygame.draw.circle(marker, item.color, (cx, cy), 32, 7)
        pygame.draw.rect(marker, (252, 252, 252), pygame.Rect(28, 28, 34, 34), border_radius=2)
        pygame.draw.rect(marker, (219, 219, 219), pygame.Rect(28, 28, 34, 34), 2, border_radius=2)

        rect = marker.get_rect(center=(int(cell_center[0]), int(cell_center[1])))
        surface.blit(marker, rect)

        if item.cell == item.goal_cell:
            pygame.draw.rect(
                surface,
                (86, 164, 108),
                self.cell_rect(item.goal_cell).inflate(-16, -16),
                width=3,
                border_radius=10,
            )

    def _draw_item(self, surface: pygame.Surface, item: Item, center: Vec2) -> None:
        cx, cy = int(center[0]), int(center[1])

        if item.goal_cell is None:
            # Rock => 기존 박스에서 더 크게 만들고 ROCK을 추가함
            size = 64
            square = pygame.Surface((size, size), pygame.SRCALPHA)
            pygame.draw.rect(square, (*item.color, 195), pygame.Rect(0, 0, size, size), border_radius=3)
            pygame.draw.rect(square, item.color, pygame.Rect(0, 0, size, size), 4, border_radius=3)
            surface.blit(square, square.get_rect(center=(cx, cy)))
            label = self.small_font.render(item.label, True, (255, 255, 255))
            surface.blit(label, label.get_rect(center=(cx, cy)))
        else:
            # Box =>  기존 박스
            size = 34
            square = pygame.Surface((size, size), pygame.SRCALPHA)
            pygame.draw.rect(square, (*item.color, 195), pygame.Rect(0, 0, size, size), border_radius=3)
            pygame.draw.rect(square, item.color, pygame.Rect(0, 0, size, size), 2, border_radius=3)
            surface.blit(square, square.get_rect(center=(cx, cy)))

    def _draw_robot(self, surface: pygame.Surface, robot: RobotArm) -> None:
        rect = self.robot_icon.get_rect(midbottom=(int(robot.icon_pos[0]), int(robot.icon_pos[1])))
        surface.blit(self.robot_icon, rect)
        label = self.small_font.render(robot.robot_id, True, TEXT)
        surface.blit(label, (rect.centerx - label.get_width() // 2, rect.bottom - 6))

    def _draw_robot_reach(self, surface: pygame.Surface, robot: RobotArm) -> None:
        if robot.tip_pos == robot.anchor:
            return
        color = ARM_BUSY if robot.active else ARM_LINE
        pygame.draw.line(surface, color, robot.anchor, robot.tip_pos, 4)
        pygame.draw.circle(surface, TIP, (int(robot.tip_pos[0]), int(robot.tip_pos[1])), 6)
        pygame.draw.circle(surface, (235, 242, 252), (int(robot.tip_pos[0]), int(robot.tip_pos[1])), 10, 2)


    def _lerp(self, start: Vec2, end: Vec2, t: float) -> Vec2:
        return (
            start[0] + (end[0] - start[0]) * t,
            start[1] + (end[1] - start[1]) * t,
        )

    def _smoothstep(self, t: float) -> float:
        return t * t * (3.0 - 2.0 * t)

    def _pick_pose(self, anchor: Vec2, tip: Vec2, t: float) -> Vec2:
        offset = math.sin(t * math.pi) * 20.0
        dx = tip[0] - anchor[0]
        dy = tip[1] - anchor[1]
        length = max(math.hypot(dx, dy), 1.0)
        nx, ny = dx / length, dy / length
        return (tip[0] + nx * offset, tip[1] + ny * offset)

    def _segments_intersect(self, p1: Vec2, p2: Vec2, q1: Vec2, q2: Vec2) -> bool:
        def orient(a, b, c):
            return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

        def on_segment(a, b, c):
            return min(a[0], b[0]) <= c[0] <= max(a[0], b[0]) and min(a[1], b[1]) <= c[1] <= max(a[1], b[1])

        o1 = orient(p1, p2, q1)
        o2 = orient(p1, p2, q2)
        o3 = orient(q1, q2, p1)
        o4 = orient(q1, q2, p2)

        if (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0):
            return True

        eps = 1e-6
        if abs(o1) < eps and on_segment(p1, p2, q1):
            return True
        if abs(o2) < eps and on_segment(p1, p2, q2):
            return True
        if abs(o3) < eps and on_segment(q1, q2, p1):
            return True
        if abs(o4) < eps and on_segment(q1, q2, p2):
            return True

        return False
