"""
Multi-Robot Pick-and-Place Simulation Manager
==============================================

Dynamic cube spawning version.

핵심 변경:
- XML의 obj_task1~4를 hidden object pool로 등록
- 시작 시 zone_objects는 비어 있음
- spawn_object_at_zone(zone_id) 호출 시 hidden cube를 source zone으로 이동
- goal_marker1~4를 goal zone에 표시 가능
- 기존 pick/place/robot motion 로직은 유지
"""

import mujoco
import mujoco.viewer
import numpy as np
import time
import argparse
import json
import os

# ──────────────────────────────────────────────
# Configuration
# ──────────────────────────────────────────────
SCENE_XML = "multi_robot_scene.xml"
CELL_SIZE = 0.4


def _read_grid_size() -> int:
    """
    Read grid size from environment.

    Preferred:
        OMX_GRID_SIZE

    Fallback:
        GRID_SIZE

    Default:
        4
    """
    raw = os.getenv("OMX_GRID_SIZE") or os.getenv("GRID_SIZE") or "4"

    try:
        grid_size = int(raw)
    except ValueError as exc:
        raise ValueError(
            f"Invalid grid size value: {raw}. "
            "Use an integer such as 4, 5, 6, or 7."
        ) from exc

    if grid_size < 2:
        raise ValueError("GRID_SIZE must be at least 2.")

    return grid_size


GRID_SIZE = _read_grid_size()
ROBOT_GRID_SIZE = GRID_SIZE - 1
TOTAL_ZONES = GRID_SIZE * GRID_SIZE
TOTAL_ROBOTS = ROBOT_GRID_SIZE * ROBOT_GRID_SIZE

# ──────────────────────────────────────────────
# Grid layout helpers
# ──────────────────────────────────────────────
def zone_center(zone_id: int) -> tuple[float, float]:
    """
    d x d grid의 zone 번호를 MuJoCo 좌표계 중심점으로 변환.

    Zone numbering:
        row-major order

    4x4 example:
         1  2  3  4
         5  6  7  8
         9 10 11 12
        13 14 15 16
    """
    zone_id = int(zone_id)

    if zone_id < 1 or zone_id > TOTAL_ZONES:
        raise ValueError(
            f"zone_id out of range: zone_id={zone_id}, "
            f"valid=1~{TOTAL_ZONES}, GRID_SIZE={GRID_SIZE}"
        )

    idx = zone_id - 1
    col = idx % GRID_SIZE
    row = idx // GRID_SIZE

    x = col * CELL_SIZE + CELL_SIZE / 2
    y = (GRID_SIZE - 1 - row) * CELL_SIZE + CELL_SIZE / 2

    return x, y


def robot_position(robot_id: int) -> tuple[float, float]:
    """
    d x d zone grid에서 robot base 좌표 계산.

    d x d zones이면 robot은 (d-1) x (d-1)로 배치된다.
    """
    robot_id = int(robot_id)

    if robot_id < 1 or robot_id > TOTAL_ROBOTS:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{TOTAL_ROBOTS}, GRID_SIZE={GRID_SIZE}"
        )

    idx = robot_id - 1
    col = idx % ROBOT_GRID_SIZE
    row = idx // ROBOT_GRID_SIZE

    x = (col + 1) * CELL_SIZE
    y = (GRID_SIZE - 1 - row) * CELL_SIZE

    return x, y


def robot_adjacent_zones(robot_id: int) -> list[int]:
    """
    robot_id가 접근 가능한 2x2 zone block을 반환한다.

    4x4 example:
        R1 -> [1, 2, 5, 6]
        R9 -> [11, 12, 15, 16]

    5x5 example:
        R1  -> [1, 2, 6, 7]
        R16 -> [19, 20, 24, 25]
    """
    robot_id = int(robot_id)

    if robot_id < 1 or robot_id > TOTAL_ROBOTS:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{TOTAL_ROBOTS}, GRID_SIZE={GRID_SIZE}"
        )

    idx = robot_id - 1
    col = idx % ROBOT_GRID_SIZE
    row = idx // ROBOT_GRID_SIZE

    top_left = row * GRID_SIZE + col + 1

    return [
        top_left,
        top_left + 1,
        top_left + GRID_SIZE,
        top_left + GRID_SIZE + 1,
    ]
# ──────────────────────────────────────────────
# Robot Controller
# ──────────────────────────────────────────────
class RobotController:
    """Controls a single OMX robot in the simulation."""

    # Actuator indices within each robot
    J1, J2, J3, J4, J5, GRIP = 0, 1, 2, 3, 4, 5
    ACTUATORS_PER_ROBOT = 6

    # Gripper values
    GRIPPER_OPEN = 0.916
    GRIPPER_CLOSE = 0.0

    def __init__(self, model, data, robot_id: int):
        self.model = model
        self.data = data
        self.robot_id = robot_id
        self.prefix = f"r{robot_id}_"

        self.actuator_offset = (robot_id - 1) * self.ACTUATORS_PER_ROBOT

        # State
        self.holding_object = None
        self.weld_id = None
        self.status = "IDLE"
        self.current_target_zone = None

        # Async waypoint execution state
        self.waypoint_queue = []
        self.current_wp_index = 0
        self.wp_start_time = None
        self.prev_ctrl = None
        self.action_callback = None

        # Robot geometry
        self.base_x, self.base_y = robot_position(robot_id)
        self.adjacent_zones = robot_adjacent_zones(robot_id)

        print(
            f"  Robot {robot_id}: pos=({self.base_x:.2f}, {self.base_y:.2f}), "
            f"zones={self.adjacent_zones}"
        )

    def set_ctrl(self, joint_values):
        """Set all 6 actuator values [J1-J5, Gripper]."""
        for i, val in enumerate(joint_values):
            self.data.ctrl[self.actuator_offset + i] = val

    def get_ctrl(self):
        """Get current control values."""
        return [self.data.ctrl[self.actuator_offset + i] for i in range(6)]

    def get_joint_pos(self):
        """Get current joint positions."""
        positions = []
        for jname in [
            "Joint1",
            "Joint2",
            "Joint3",
            "Joint4",
            "Joint5",
            "Gripper",
            "Gripper_mimic",
        ]:
            jid = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                self.prefix + jname,
            )
            if jid >= 0:
                addr = self.model.jnt_qposadr[jid]
                positions.append(self.data.qpos[addr])
        return positions

    def get_gripper_body_id(self):
        """Get the body ID of the gripper link."""
        return mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_BODY,
            self.prefix + "link6",
        )

    def get_gripper_pos(self):
        """Get the world position of the gripper."""
        bid = self.get_gripper_body_id()
        return self.data.xpos[bid].copy()

    def zone_direction_joint1(self, zone_id: int):
        """Calculate Joint1 angle to point toward a zone center."""
        zx, zy = zone_center(zone_id)
        dx = zx - self.base_x
        dy = zy - self.base_y
        return np.arctan2(dy, dx)


# ──────────────────────────────────────────────
# Simulation Manager
# ──────────────────────────────────────────────
class SimManager:
    """Manages the multi-robot simulation."""

    def __init__(self, scene_xml=SCENE_XML):
        self.model = mujoco.MjModel.from_xml_path(scene_xml)
        self.data = mujoco.MjData(self.model)

        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)

        # Zone state: zone_id -> object body name
        self.zone_objects: dict[int, str] = {}

        # Hidden object pool
        self._hidden_objects: list[str] = []

        # Find hidden objects in scene
        self._init_objects()

        # Zone original colors cache
        self._init_zone_colors()

        # Robot controllers
        self.robots: dict[int, RobotController] = {}

        print("=" * 50)
        print("  Multi-Robot Simulation Manager")
        print("=" * 50)
        print(f"  GRID_SIZE: {GRID_SIZE}")
        print(f"  TOTAL_ZONES: {TOTAL_ZONES}")
        print(f"  TOTAL_ROBOTS: {TOTAL_ROBOTS}")
        print(f"  Actuators: {self.model.nu}")
        print(f"  Bodies: {self.model.nbody}")        
        print(f"  Objects in zones: {list(self.zone_objects.items())}")
        print(f"  Hidden objects: {self._hidden_objects}")
        print()

    
    def _init_zone_colors(self) -> None:
        """
        zone_1 ~ zone_N의 원래 색을 저장한다.

        goal 표시를 위해 zone 색을 바꿨다가,
        다음 task가 들어왔을 때 원래 색으로 복원할 수 있게 하기 위함이다.

        여기서 N은 TOTAL_ZONES이다.
        예:
            GRID_SIZE=4 -> zone_1 ~ zone_16
            GRID_SIZE=5 -> zone_1 ~ zone_25
            GRID_SIZE=7 -> zone_1 ~ zone_49
        """

        self._zone_original_rgba = {}
        for zone_id in range(1, TOTAL_ZONES + 1):
            geom_name = f"zone_{zone_id}"
            geom_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_GEOM,
                geom_name,
            )

            if geom_id >= 0:
                self._zone_original_rgba[zone_id] = self.model.geom_rgba[geom_id].copy()

    # ──────────────────────────────────────────────
    # Object pool / dynamic spawning
    # ──────────────────────────────────────────────
    def _init_objects(self):
        """
        XML에 미리 숨겨둔 obj_task1~4를 hidden object pool로 등록한다.

        기존 방식:
            obj_zone1, obj_zone6, obj_zone11, obj_zone16이
            시작부터 특정 zone에 있다고 가정.

        변경 방식:
            obj_task1~4는 시작 시 z=-5 위치에 숨겨져 있음.
            /task_spec 또는 spawn 함수 호출 시 source zone으로 이동시켜
            동적으로 생성된 것처럼 사용.
        """
        self._hidden_objects = []
        self.zone_objects.clear()

        for i in range(self.model.nbody):
            name = mujoco.mj_id2name(
                self.model,
                mujoco.mjtObj.mjOBJ_BODY,
                i,
            )

            if name and name.startswith("obj_task"):
                self._hidden_objects.append(name)

        self._hidden_objects.sort()
        print(f"  [OBJECT POOL] hidden objects: {self._hidden_objects}")

    def spawn_object_at_zone(self, zone_id: int) -> str | None:
        """
        숨겨진 obj_taskN 하나를 꺼내서 zone_id 위치로 이동시킨다.

        MuJoCo는 실행 중 새로운 body를 추가하기 어렵기 때문에,
        XML에 미리 숨겨둔 obj_task1~4를 source zone으로 이동시키는 방식으로
        cube spawn을 구현한다.

        Args:
            zone_id: cube를 생성할 zone 번호

        Returns:
            obj_name: spawn된 MuJoCo body 이름
            None: spawn 실패
        """
        if not self._hidden_objects:
            print("  [WARN] spawn 가능한 hidden object가 없음")
            return None

        obj_name = self._hidden_objects.pop(0)
        joint_name = f"{obj_name}_joint"

        obj_jid = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            joint_name,
        )

        if obj_jid < 0:
            print(f"  [ERROR] joint not found: {joint_name}")
            self._hidden_objects.append(obj_name)
            self._hidden_objects.sort()
            return None

        obj_qadr = self.model.jnt_qposadr[obj_jid]
        obj_dadr = self.model.jnt_dofadr[obj_jid]

        zx, zy = zone_center(zone_id)

        # freejoint qpos: [x, y, z, qw, qx, qy, qz]
        self.data.qpos[obj_qadr:obj_qadr + 3] = [zx, zy, 0.015]
        self.data.qpos[obj_qadr + 3:obj_qadr + 7] = [1.0, 0.0, 0.0, 0.0]

        # freejoint qvel: [vx, vy, vz, wx, wy, wz]
        self.data.qvel[obj_dadr:obj_dadr + 6] = 0.0

        self.zone_objects[zone_id] = obj_name

        mujoco.mj_forward(self.model, self.data)

        print(f"  [SPAWN] {obj_name} → zone {zone_id} ({zx:.3f}, {zy:.3f})")
        return obj_name

    def spawn_named_object_at_zone(self, obj_name: str, zone_id: int) -> bool:
        """
        특정 obj_taskN을 특정 zone에 강제로 spawn한다.
        C1 -> obj_task1처럼 deterministic mapping을 만들기 위해 사용.
        """
        try:
            zx, zy = zone_center(zone_id)
        except Exception as exc:
            print(f"[SPAWN FAIL] invalid zone_id={zone_id}: {exc}")
            return False

        body_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_BODY,
            obj_name,
        )
        if body_id < 0:
            print(f"[SPAWN FAIL] body not found: {obj_name}")
            return False

        joint_name = f"{obj_name}_joint"
        joint_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            joint_name,
        )
        if joint_id < 0:
            print(f"[SPAWN FAIL] joint not found: {joint_name}")
            return False

        qpos_adr = self.model.jnt_qposadr[joint_id]
        dof_adr = self.model.jnt_dofadr[joint_id]

        # freejoint qpos: x, y, z, qw, qx, qy, qz
        self.data.qpos[qpos_adr + 0] = zx
        self.data.qpos[qpos_adr + 1] = zy
        self.data.qpos[qpos_adr + 2] = 0.035
        self.data.qpos[qpos_adr + 3] = 1.0
        self.data.qpos[qpos_adr + 4] = 0.0
        self.data.qpos[qpos_adr + 5] = 0.0
        self.data.qpos[qpos_adr + 6] = 0.0

        # freejoint qvel: vx, vy, vz, wx, wy, wz
        self.data.qvel[dof_adr:dof_adr + 6] = 0.0

        # 같은 obj_name이 다른 zone에 등록돼 있으면 먼저 제거 (relay 안전성)
        for zid in [z for z, o in self.zone_objects.items() if o == obj_name]:
            self.zone_objects.pop(zid, None)

        # 이번 zone에 등록 — /sim_state publish가 이걸 읽어서 cube_states를 만든다
        self.zone_objects[zone_id] = obj_name

        mujoco.mj_forward(self.model, self.data)

        print(f"  [SPAWN] {obj_name} → zone {zone_id} ({zx:.3f}, {zy:.3f})")
        return True


    def hide_object(self, obj_name: str) -> None:
        """
        obj_taskN을 다시 화면 밖으로 숨긴다.
        """
        joint_name = f"{obj_name}_joint"

        obj_jid = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            joint_name,
        )

        if obj_jid < 0:
            print(f"  [ERROR] joint not found: {joint_name}")
            return

        obj_qadr = self.model.jnt_qposadr[obj_jid]
        obj_dadr = self.model.jnt_dofadr[obj_jid]

        self.data.qpos[obj_qadr:obj_qadr + 3] = [0.0, 0.0, -5.0]
        self.data.qpos[obj_qadr + 3:obj_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[obj_dadr:obj_dadr + 6] = 0.0

        remove_zones = [
            zone_id
            for zone_id, current_obj in self.zone_objects.items()
            if current_obj == obj_name
        ]

        for zone_id in remove_zones:
            self.zone_objects.pop(zone_id, None)

        if obj_name not in self._hidden_objects:
            self._hidden_objects.append(obj_name)
            self._hidden_objects.sort()

        mujoco.mj_forward(self.model, self.data)

        print(f"  [HIDE] {obj_name}")

    def spawn_goal_marker_at_zone(self, marker_id: int, zone_id: int) -> str | None:
        """
        goal_marker body를 실제로 이동시키지 않고,
        기존 zone_N geom의 색을 바꿔서 goal zone을 표시한다.

        marker_id:
            1: red
            2: blue
            3: yellow
            4: orange

        Returns:
            표시된 zone geom 이름. 예: "zone_11"
        """
        color_map = {
            1: [0.90, 0.35, 0.35, 1.0],
            2: [0.35, 0.35, 0.90, 1.0],
            3: [0.90, 0.90, 0.35, 1.0],
            4: [0.90, 0.60, 0.25, 1.0],
            5: [0.35, 0.80, 0.45, 1.0],
            6: [0.75, 0.40, 0.90, 1.0],
            7: [0.35, 0.85, 0.85, 1.0],
            8: [0.90, 0.40, 0.75, 1.0],
            9: [0.60, 0.40, 0.25, 1.0],
            10: [0.30, 0.60, 0.90, 1.0],
            11: [0.65, 0.90, 0.35, 1.0],
            12: [0.90, 0.30, 0.55, 1.0],
            13: [0.30, 0.75, 0.60, 1.0],
            14: [0.90, 0.75, 0.35, 1.0],
            15: [0.55, 0.55, 0.55, 1.0],
            16: [0.95, 0.95, 0.95, 1.0],
        }

        geom_name = f"zone_{zone_id}"
        geom_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_GEOM,
            geom_name,
        )

        if geom_id < 0:
            print(f"  [ERROR] goal zone geom not found: {geom_name}")
            return None

        rgba = color_map.get(marker_id, [0.2, 1.0, 0.2, 1.0])
        self.model.geom_rgba[geom_id] = rgba

        print(f"  [GOAL ZONE] {geom_name} highlighted by marker {marker_id}")
        return geom_name
    
    def show_goal_marker(self, zone_id: int, marker_name: str) -> None:
        """
        기존 코드 호환용.
        goal_marker body를 이동시키는 대신 zone 색을 바꾼다.
        """
        try:
            marker_id = int(marker_name.replace("goal_marker", ""))
        except ValueError:
            print(f"  [ERROR] invalid marker name: {marker_name}")
            return

        self.spawn_goal_marker_at_zone(marker_id, zone_id)

    def reset_goal_marked_zones(self) -> None:
        """
        goal 표시로 바꿨던 zone 색을 원래 색으로 복원한다.
        /task_spec이 새로 들어올 때 이전 goal 색이 남지 않게 하기 위함.
        """
        if not hasattr(self, "_zone_original_rgba"):
            return

        for zone_id, rgba in self._zone_original_rgba.items():
            geom_name = f"zone_{zone_id}"
            geom_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_GEOM,
                geom_name,
            )

            if geom_id >= 0:
                self.model.geom_rgba[geom_id] = rgba.copy()

        mujoco.mj_forward(self.model, self.data)

        print("  [GOAL ZONE] reset all highlighted zones")

    # ──────────────────────────────────────────────
    # Robot / object manipulation
    # ──────────────────────────────────────────────
    def add_robot(self, robot_id: int):
        """Add a robot controller."""
        controller = RobotController(self.model, self.data, robot_id)
        self.robots[robot_id] = controller
        return controller

    def attach_object(self, robot_id: int, object_body_name: str):
        """
        Attach an object to a robot's gripper.
        실제로는 update_held_objects()에서 gripper 위치를 따라가게 한다.
        """
        robot = self.robots[robot_id]
        robot.holding_object = object_body_name

        for zid, oname in list(self.zone_objects.items()):
            if oname == object_body_name:
                del self.zone_objects[zid]
                break

        print(f"  [ATTACH] Robot {robot_id} grabbed {object_body_name}")

    def detach_object(self, robot_id: int, target_zone_id: int):
        """Detach object from robot's gripper and place it in target zone."""
        robot = self.robots[robot_id]

        if robot.holding_object is None:
            print(f"  [WARN] Robot {robot_id} not holding anything")
            return False

        obj_name = robot.holding_object
        obj_jnt_name = obj_name + "_joint"

        obj_jid = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            obj_jnt_name,
        )

        if obj_jid < 0:
            print(f"  [ERROR] joint not found: {obj_jnt_name}")
            return False

        obj_qadr = self.model.jnt_qposadr[obj_jid]
        obj_dadr = self.model.jnt_dofadr[obj_jid]

        zx, zy = zone_center(target_zone_id)

        self.data.qpos[obj_qadr:obj_qadr + 3] = [zx, zy, 0.015]
        self.data.qpos[obj_qadr + 3:obj_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[obj_dadr:obj_dadr + 6] = 0.0

        self.zone_objects[target_zone_id] = obj_name
        robot.holding_object = None

        mujoco.mj_forward(self.model, self.data)

        print(f"  [DETACH] Robot {robot_id} placed {obj_name} in zone {target_zone_id}")
        return True

    def update_held_objects(self):
        """Move held objects to follow gripper positions. Call each timestep."""
        for rid, robot in self.robots.items():
            if robot.holding_object is not None:
                obj_name = robot.holding_object
                obj_jnt_name = obj_name + "_joint"

                obj_jid = mujoco.mj_name2id(
                    self.model,
                    mujoco.mjtObj.mjOBJ_JOINT,
                    obj_jnt_name,
                )

                if obj_jid < 0:
                    continue

                obj_qadr = self.model.jnt_qposadr[obj_jid]
                obj_dadr = self.model.jnt_dofadr[obj_jid]

                grip_pos = robot.get_gripper_pos()

                self.data.qpos[obj_qadr:obj_qadr + 3] = grip_pos
                self.data.qpos[obj_qadr + 3:obj_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
                self.data.qvel[obj_dadr:obj_dadr + 6] = 0.0

    def check_collision(self, robot_id: int, zone_id: int):
        """Check if another robot is already reaching for the same zone."""
        for rid, robot in self.robots.items():
            if rid != robot_id and robot.current_target_zone == zone_id:
                return rid
        return None

    # ──────────────────────────────────────────────
    # State output
    # ──────────────────────────────────────────────
    def get_state(self):
        """Get current simulation state for BT condition nodes."""
        state = {
            "zone_objects": dict(self.zone_objects),
            "robot_states": {},
        }

        for rid, robot in self.robots.items():
            state["robot_states"][rid] = {
                "holding": robot.holding_object,
                "adjacent_zones": robot.adjacent_zones,
                "status": robot.status,
                "target_zone": robot.current_target_zone,
            }

        return state

    def get_sim_state_json(self, goals: dict | None = None) -> str:
        """
        ROS2 /sim_state 토픽 publish용 JSON 문자열 반환.

        goals 예:
            {"C1": 11, "C2": 9}
        """
        state = {
            "zone_objects": {str(k): v for k, v in self.zone_objects.items()},
        }

        if goals:
            state["goals"] = goals

        return json.dumps(state)


# ──────────────────────────────────────────────
# Motion primitives
# ──────────────────────────────────────────────
def interpolate_ctrl(ctrl_start, ctrl_end, alpha):
    """Cosine easing interpolation."""
    alpha = np.clip(alpha, 0.0, 1.0)
    smooth = 0.5 * (1 - np.cos(np.pi * alpha))
    return (1 - smooth) * np.array(ctrl_start) + smooth * np.array(ctrl_end)


def start_waypoints(robot, waypoints, sim_time, callback=None):
    """Start async waypoint execution for a robot."""
    robot.waypoint_queue = waypoints
    robot.current_wp_index = 0
    robot.wp_start_time = sim_time
    robot.prev_ctrl = np.array(robot.get_ctrl())
    robot.action_callback = callback

    if waypoints:
        print(f"  [{sim_time:.1f}s] R{robot.robot_id} >> {waypoints[0]['name']}")


def update_robot_motion(robot, sim_time):
    """Update one robot's motion. Returns True if still moving, False if done."""
    if not robot.waypoint_queue or robot.current_wp_index >= len(robot.waypoint_queue):
        return False

    wp = robot.waypoint_queue[robot.current_wp_index]
    elapsed = sim_time - robot.wp_start_time
    alpha = elapsed / wp["duration"]

    target = np.array(wp["ctrl"])
    robot.set_ctrl(interpolate_ctrl(robot.prev_ctrl, target, alpha))

    if elapsed >= wp["duration"]:
        robot.prev_ctrl = target.copy()
        robot.current_wp_index += 1
        robot.wp_start_time = sim_time

        if robot.current_wp_index >= len(robot.waypoint_queue):
            if robot.action_callback:
                robot.action_callback()
            return False

        next_wp = robot.waypoint_queue[robot.current_wp_index]
        print(f"  [{sim_time:.1f}s] R{robot.robot_id} >> {next_wp['name']}")

    return True


# ──────────────────────────────────────────────
# High-level actions
# ──────────────────────────────────────────────
GRASP_J2, GRASP_J3, GRASP_J4, GRASP_J5 = 0.38, 0.0, 0.558, 0.0
GRIPPER_OPEN = 0.916
GRIPPER_CLOSE = 0.0
HOME = [0.0, 0.0, 0.0, 0.0, 0.0, GRIPPER_OPEN]


def make_pick_sequence(robot, zone_id: int):
    """Full pick waypoint sequence."""
    j1 = robot.zone_direction_joint1(zone_id)
    return [
        {"name": "Home", "ctrl": HOME, "duration": 1.0},
        {
            "name": f"Rotate to zone {zone_id}",
            "ctrl": [j1, 0.0, 0.0, 0.0, 0.0, GRIPPER_OPEN],
            "duration": 1.5,
        },
        {
            "name": f"Reach zone {zone_id}",
            "ctrl": [j1, GRASP_J2, GRASP_J3, GRASP_J4, GRASP_J5, GRIPPER_OPEN],
            "duration": 2.0,
        },
        {
            "name": "Close gripper",
            "ctrl": [j1, GRASP_J2, GRASP_J3, GRASP_J4, GRASP_J5, GRIPPER_CLOSE],
            "duration": 1.0,
        },
        {
            "name": "Lift up",
            "ctrl": [j1, 0.1, 0.0, 0.2, 0.0, GRIPPER_CLOSE],
            "duration": 1.5,
        },
        {
            "name": "Return home",
            "ctrl": [0.0, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE],
            "duration": 1.5,
        },
    ]


def make_place_sequence(robot, zone_id: int):
    """Full place waypoint sequence."""
    j1 = robot.zone_direction_joint1(zone_id)
    return [
        {
            "name": f"Rotate to zone {zone_id}",
            "ctrl": [j1, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE],
            "duration": 1.5,
        },
        {
            "name": f"Lower to zone {zone_id}",
            "ctrl": [j1, GRASP_J2, GRASP_J3, GRASP_J4, GRASP_J5, GRIPPER_CLOSE],
            "duration": 2.0,
        },
        {
            "name": "Open gripper",
            "ctrl": [j1, GRASP_J2, GRASP_J3, GRASP_J4, GRASP_J5, GRIPPER_OPEN],
            "duration": 1.0,
        },
        {
            "name": "Lift up",
            "ctrl": [j1, 0.1, 0.0, 0.2, 0.0, GRIPPER_OPEN],
            "duration": 1.5,
        },
        {
            "name": "Return home",
            "ctrl": HOME,
            "duration": 1.5,
        },
    ]


# ──────────────────────────────────────────────
# Async action dispatchers
# ──────────────────────────────────────────────
def dispatch_pick(sim: SimManager, robot_id: int, zone_id: int):
    """Start an async pick action. Returns status string."""
    robot = sim.robots[robot_id]

    if robot.status != "IDLE":
        print(f"  [BUSY] Robot {robot_id} is {robot.status}")
        return "FAIL_BUSY"

    if zone_id not in robot.adjacent_zones:
        print(f"  [FAIL] Zone {zone_id} not reachable by Robot {robot_id}")
        return "FAIL_OUT_OF_REACH"

    has_object = zone_id in sim.zone_objects

    print(f"\n{'=' * 40}")
    print(f"  PICK: Robot {robot_id} → Zone {zone_id} {'(has object)' if has_object else '(empty!)'}")
    print(f"{'=' * 40}")

    robot.status = "PICKING"
    robot.current_target_zone = zone_id

    waypoints = make_pick_sequence(robot, zone_id)

    attach_after_wp = 3

    def on_complete():
        robot.status = "IDLE"
        robot.current_target_zone = None
        if robot.holding_object:
            print(f"  [RESULT] Robot {robot_id} pick SUCCESS")
        else:
            print(f"  [RESULT] Robot {robot_id} pick FAILED")

    robot._pick_zone = zone_id
    robot._pick_has_object = has_object
    robot._attach_after_wp = attach_after_wp
    robot.action_callback = on_complete

    start_waypoints(robot, waypoints, sim.data.time, on_complete)
    return "STARTED"


def dispatch_place(sim: SimManager, robot_id: int, zone_id: int):
    """Start an async place action. Returns status string."""
    robot = sim.robots[robot_id]

    if robot.status != "IDLE":
        print(f"  [BUSY] Robot {robot_id} is {robot.status}")
        return "FAIL_BUSY"

    if zone_id not in robot.adjacent_zones:
        print(f"  [FAIL] Zone {zone_id} not reachable by Robot {robot_id}")
        return "FAIL_OUT_OF_REACH"

    if robot.holding_object is None:
        print(f"  [FAIL] Robot {robot_id} not holding anything")
        return "FAIL_NOT_HOLDING"

    if zone_id in sim.zone_objects:
        print(f"  [FAIL] Zone {zone_id} already occupied by {sim.zone_objects[zone_id]}")
        return "FAIL_ZONE_OCCUPIED"

    conflict = sim.check_collision(robot_id, zone_id)
    if conflict is not None:
        print(f"  [COLLISION] Robot {robot_id} & Robot {conflict} both targeting Zone {zone_id}!")
        return "FAIL_COLLISION"

    print(f"\n{'=' * 40}")
    print(f"  PLACE: Robot {robot_id} → Zone {zone_id}")
    print(f"{'=' * 40}")

    robot.status = "PLACING"
    robot.current_target_zone = zone_id

    waypoints = make_place_sequence(robot, zone_id)

    robot._detach_after_wp = 2
    robot._place_zone = zone_id

    def on_complete():
        robot.status = "IDLE"
        robot.current_target_zone = None
        print(f"  [RESULT] Robot {robot_id} place SUCCESS in zone {zone_id}")

    start_waypoints(robot, waypoints, sim.data.time, on_complete)
    return "STARTED"


# ──────────────────────────────────────────────
# Simulation loop
# ──────────────────────────────────────────────
def run_simulation(sim: SimManager, viewer):
    """Main loop: updates all robots simultaneously."""
    while viewer.is_running():
        run_one_step(sim, viewer)


def run_one_step(sim: SimManager, viewer):
    """Run one simulation step with all robot updates. Returns False if viewer closed."""
    if not viewer.is_running():
        return False

    sim_time = sim.data.time

    for rid, robot in sim.robots.items():
        still_moving = update_robot_motion(robot, sim_time)

        # Attach event
        if still_moving and hasattr(robot, "_attach_after_wp"):
            if robot.current_wp_index == robot._attach_after_wp + 1:
                conflict = sim.check_collision(rid, robot._pick_zone)

                if conflict is not None:
                    print(f"  [COLLISION] Robot {rid} & Robot {conflict} collided at Zone {robot._pick_zone}!")
                    print("  [COLLISION] Both robots return empty-handed.")
                    robot._pick_has_object = False

                    other = sim.robots[conflict]
                    other._pick_has_object = False

                elif robot._pick_has_object:
                    obj_name = sim.zone_objects.get(robot._pick_zone)
                    if obj_name and robot.holding_object is None:
                        sim.attach_object(rid, obj_name)

                robot._attach_after_wp = -1

        # Detach event
        if still_moving and hasattr(robot, "_detach_after_wp"):
            if robot.current_wp_index == robot._detach_after_wp + 1:
                if robot.holding_object is not None:
                    sim.detach_object(rid, robot._place_zone)

                robot._detach_after_wp = -1

    sim.update_held_objects()

    mujoco.mj_step(sim.model, sim.data)
    viewer.sync()

    time.sleep(max(0, sim.model.opt.timestep - 0.0001))
    return True


# ──────────────────────────────────────────────
# Interactive waypoint finder
# ──────────────────────────────────────────────
def find_waypoints_mode(sim: SimManager):
    """Interactive mode to find joint values using the viewer."""
    robot = sim.add_robot(5)

    print("\n" + "=" * 50)
    print("  INTERACTIVE WAYPOINT FINDER")
    print("=" * 50)
    print("  Use the MuJoCo viewer Control panel to move joints.")
    print("  Robot 5 actuators are indices 24-29")
    print(f"  R5 adjacent zones: {robot.adjacent_zones}")
    print("  Press Ctrl+C to exit.")
    print("=" * 50)

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        while viewer.is_running():
            mujoco.mj_step(sim.model, sim.data)
            viewer.sync()
            time.sleep(sim.model.opt.timestep)


# ──────────────────────────────────────────────
# Demo scenarios
# ──────────────────────────────────────────────
def demo_single(sim: SimManager):
    """Demo: Single robot R5 picks zone 6, places zone 11."""
    sim.add_robot(5)

    # Dynamic spawn for demo
    sim.spawn_object_at_zone(6)
    sim.spawn_goal_marker_at_zone(1, 11)

    print("\n" + "=" * 50)
    print("  DEMO: Robot 5 picks zone 6 → places zone 11")
    print("=" * 50)

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        for _ in range(200):
            mujoco.mj_step(sim.model, sim.data)
            viewer.sync()
            time.sleep(sim.model.opt.timestep)

        dispatch_pick(sim, 5, 6)
        while sim.robots[5].status != "IDLE":
            if not run_one_step(sim, viewer):
                return

        dispatch_place(sim, 5, 11)
        while sim.robots[5].status != "IDLE":
            if not run_one_step(sim, viewer):
                return

        print(f"\n  Final state: {sim.get_state()['zone_objects']}")
        print("  Demo complete. Close viewer to exit.")

        while viewer.is_running():
            run_one_step(sim, viewer)


def demo_multi(sim: SimManager):
    """
    Demo: Multiple robots act simultaneously.

    Dynamic spawn:
    - obj_task1 at zone 1
    - obj_task2 at zone 6
    - obj_task3 at zone 16
    """
    for rid in range(1, TOTAL_ROBOTS + 1):
        sim.add_robot(rid)
    # Dynamic spawn for demo
    sim.spawn_object_at_zone(1)
    sim.spawn_object_at_zone(6)
    sim.spawn_object_at_zone(16)

    sim.spawn_goal_marker_at_zone(1, 2)
    sim.spawn_goal_marker_at_zone(2, 11)
    sim.spawn_goal_marker_at_zone(3, 15)

    print("\n" + "=" * 50)
    print("  DEMO: Multi-robot simultaneous actions")
    print("=" * 50)
    print(f"  Initial objects: {sim.get_state()['zone_objects']}")
    print()

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        for _ in range(200):
            mujoco.mj_step(sim.model, sim.data)
            viewer.sync()
            time.sleep(sim.model.opt.timestep)

        # Phase 1
        print("\n>>> PHASE 1: Simultaneous picks")
        dispatch_pick(sim, 1, 1)
        dispatch_pick(sim, 5, 6)
        dispatch_pick(sim, 9, 16)

        while any(sim.robots[rid].status != "IDLE" for rid in [1, 5, 9]):
            if not run_one_step(sim, viewer):
                return

        print(f"\n  After picks: {sim.get_state()['zone_objects']}")

        # Phase 2
        print("\n>>> PHASE 2: Simultaneous places")
        dispatch_place(sim, 1, 2)
        dispatch_place(sim, 5, 11)
        dispatch_place(sim, 9, 15)

        while any(sim.robots[rid].status != "IDLE" for rid in [1, 5, 9]):
            if not run_one_step(sim, viewer):
                return

        print(f"\n  After places: {sim.get_state()['zone_objects']}")

        # Phase 3
        print("\n>>> PHASE 3: Collision test (R1 & R2 both target zone 2)")
        dispatch_pick(sim, 1, 2)
        dispatch_pick(sim, 2, 2)

        while any(sim.robots[rid].status != "IDLE" for rid in [1, 2]):
            if not run_one_step(sim, viewer):
                return

        print(f"\n  Final state: {sim.get_state()['zone_objects']}")
        print("  Demo complete. Close viewer to exit.")

        while viewer.is_running():
            run_one_step(sim, viewer)


# ──────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Multi-Robot Simulation Manager")
    parser.add_argument("--find", action="store_true", help="Interactive waypoint finder mode")
    parser.add_argument("--single", action="store_true", help="Single robot demo (R5)")
    parser.add_argument("--multi", action="store_true", help="Multi-robot demo (9 robots)")
    args = parser.parse_args()

    sim = SimManager()

    if args.find:
        find_waypoints_mode(sim)
    elif args.single:
        demo_single(sim)
    elif args.multi:
        demo_multi(sim)
    else:
        demo_multi(sim)