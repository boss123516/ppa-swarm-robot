"""
scenarios/swarm_robot/bt_nodes.py
=================================

py_bt_ros용 swarm_robot scenario 노드 정의.

역할:
    XML tag를 실제 Python BT node로 연결한다.

사용 XML 예:
    <SelectContributableCube/>
    <AllocationCheck/>
    <Reach zone="{cube_current_zone}"/>
    <Pick cube="{target_cube}"/>
    <Reach zone="{closer_zone}"/>
    <Place zone="{closer_zone}"/>

중요 설계:
    - SelectContributableCube는 기존 contribution checking과 cube selection을 통합한 노드다.
    - Reach는 semantic node다. 실제 ROS Action을 보내지 않는다.
    - 실제 이동은 Pick / Place 내부 low-level sequence가 담당한다.
    - Pick은 /bt/pick BTPick action을 호출한다.
    - Place는 /bt/place BTPlace action을 호출한다.
    - Place 성공 시점에 next_move와 local assignment를 clear한다.
    - 각 py_bt_ros process는 하나의 robot namespace로 실행된다.
      예: --ns /robot_3 → robot_id = 3
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

from std_msgs.msg import String
from action_msgs.msg import GoalStatus

from modules.base_bt_nodes import (
    BTNodeList,
    Status,
    Node,
    Sequence,
    Fallback,
    ReactiveSequence,
    ReactiveFallback,
)

from modules.base_bt_nodes_ros import ActionWithROSAction
from modules.utils import config as GLOBAL_CONFIG

from omx_sim_interfaces.action import BTPick, BTPlace


# ---------------------------------------------------------------------
# Grid configuration
# ---------------------------------------------------------------------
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
TOTAL_ZONES = GRID_SIZE * GRID_SIZE
TOTAL_ROBOTS = (GRID_SIZE - 1) ** 2


# ---------------------------------------------------------------------
# Allocation timing policy
# ---------------------------------------------------------------------
# AllocationCheck에서 next_move proposal을 모으기 위해 기다리는 tick 수.
# bt_tick_rate=1.0이면 2 tick = 약 2초.
ALLOCATION_ANNOUNCE_TICKS = 0

# winner가 Place/Home까지 끝난 뒤, loser들이 바로 다음 allocation으로 들어가지 않고
# topic/sim_state 정리 시간을 확보하기 위한 cooldown tick 수.
POST_WINNER_COOLDOWN_TICKS = 0


# ---------------------------------------------------------------------
# py_bt_ros XML tag 등록
# ---------------------------------------------------------------------
CUSTOM_ACTION_NODES = [
    "SelectContributableCube",
    "PublishHelpRequest",
    "Reach",
    "Pick",
    "Place",
    "ClearPlannedMove",
]
CUSTOM_CONDITION_NODES = [
    "AllGoalsSatisfied",
    "AllocationCheck",
    "ItemAt",
    "ZoneFree",
    "IsHolding",
    "RobotAt",
]

BTNodeList.ACTION_NODES.extend(CUSTOM_ACTION_NODES)
BTNodeList.CONDITION_NODES.extend(CUSTOM_CONDITION_NODES)


# ---------------------------------------------------------------------
# Grid utility
# ---------------------------------------------------------------------
def robot_id_from_agent(agent) -> int:
    """
    agent.ros_namespace 또는 agent.agent_id에서 robot_id 추출.

    예:
        /robot_3 → 3
        robot_3  → 3
    """
    raw = getattr(agent, "ros_namespace", None) or getattr(agent, "agent_id", "")
    raw = str(raw).strip("/")

    if raw.startswith("robot_"):
        return int(raw.replace("robot_", ""))

    if raw.startswith("r") and raw[1:].isdigit():
        return int(raw[1:])

    digits = "".join(ch for ch in raw if ch.isdigit())
    if digits:
        return int(digits)

    raise ValueError(f"Cannot parse robot_id from namespace/agent_id: {raw}")


def get_reachable_zones(robot_id: int, grid_size: int = GRID_SIZE) -> list[int]:
    """
    d x d zone grid, (d-1) x (d-1) robot grid 기준 reachable zones 계산.

    4x4 기준 예:
        R1: [1, 2, 5, 6]
        R2: [2, 3, 6, 7]
        ...
        R9: [11, 12, 15, 16]

    5x5 기준:
        R1: [1, 2, 6, 7]
        ...
        R16: [19, 20, 24, 25]
    """
    d = grid_size
    robot_grid_size = d - 1
    total_robots = robot_grid_size * robot_grid_size

    if robot_id < 1 or robot_id > total_robots:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{total_robots}, GRID_SIZE={d}"
        )

    idx = robot_id - 1
    row = idx // robot_grid_size
    col = idx % robot_grid_size

    top_left = row * d + col + 1

    return [
        top_left,
        top_left + 1,
        top_left + d,
        top_left + d + 1,
    ]


def zone_to_rc(zone: int, grid_size: int = GRID_SIZE) -> tuple[int, int]:
    d = grid_size
    max_zone = d * d

    if zone < 1 or zone > max_zone:
        raise ValueError(
            f"zone out of range: zone={zone}, valid=1~{max_zone}, GRID_SIZE={d}"
        )

    row = (zone - 1) // d
    col = (zone - 1) % d
    return row, col


def manhattan_distance(a: int, b: int, grid_size: int = GRID_SIZE) -> int:
    ar, ac = zone_to_rc(a, grid_size)
    br, bc = zone_to_rc(b, grid_size)
    return abs(ar - br) + abs(ac - bc)


def get_neighbor_robots(robot_id: int, grid_size: int = GRID_SIZE) -> list[int]:
    """
    reachable_zones가 하나라도 겹치는 로봇을 neighbor로 정의.
    """
    my_zones = set(get_reachable_zones(robot_id, grid_size))
    total_robots = (grid_size - 1) ** 2

    neighbors = []

    for other_id in range(1, total_robots + 1):
        if other_id == robot_id:
            continue

        other_zones = set(get_reachable_zones(other_id, grid_size))

        if my_zones & other_zones:
            neighbors.append(other_id)

    return neighbors


def normalize_xml_var(value: Any) -> str:
    """
    XML attribute 값 정규화.

    예:
        "{cube_current_zone}" → "cube_current_zone"
    """
    return str(value).replace("{", "").replace("}", "").strip()


# ---------------------------------------------------------------------
# Shared ROS context per py_bt_ros Agent
# ---------------------------------------------------------------------

# 모듈 레벨 공유 상태 — 모든 agent가 같은 dict reference를 본다
_SHARED_CUBE_STATES: dict = {}
_SHARED_ZONE_OBJECTS: dict = {}

# PPA ZoneFree 전용 dummy state.
# 일반 SelectContributableCube는 이 dict들을 직접 보지 않는다.
_SHARED_DUMMY_STATES: dict = {}
_SHARED_DUMMY_ZONE_OBJECTS: dict = {}

_SHARED_ROBOT_STATES: dict = {}
_SHARED_NEXT_MOVES: dict = {}
# PPA help-request shared queue.
# key 예:
#   "D1@6"
# value 예:
#   {
#       "type": "CLEAR_ZONE_REQUEST",
#       "requester_robot": 1,
#       "zone": 6,
#       "blocking_object": "D1",
#       "parent_task_id": "move_C1_1_to_6",
#       "target_cube": "C1",
#       "active": True
#   }
_SHARED_HELP_REQUESTS: dict = {}

_SHARED_SUBS_INITIALIZED = False
_SHARED_SUB_LOCK = __import__("threading").Lock()

def _init_shared_subscriptions(node) -> None:
    """
    /sim_state 1개 + /robot_i/next_move TOTAL_ROBOTS개 subscription을
    모듈 레벨에서 단 한 번만 만든다.

    이전 구조:
        16개 agent × (1 sim_state + 16 next_move) = 272 sub on single node.
        SingleThreadedExecutor에선 callback이 직렬화돼서 처리량 한계.

    개선:
        sub 17개로 축소 + ReentrantCallbackGroup으로 병렬 callback 허용.
    """
    global _SHARED_SUBS_INITIALIZED

    with _SHARED_SUB_LOCK:
        if _SHARED_SUBS_INITIALIZED:
            return

        _SHARED_SUBS_INITIALIZED = True

        from rclpy.callback_groups import ReentrantCallbackGroup
        cb_group = ReentrantCallbackGroup()

        def _on_sim_state(msg: String):
            try:
                data = json.loads(msg.data)
                cube_states = data.get("cube_states", {})
                zone_objects = data.get("zone_objects", {})
                dummy_states = data.get("dummy_states", {})
                dummy_zone_objects = data.get("dummy_zone_objects", {})
                robot_states = data.get("robot_states", {})

                # 일반 target cube만 들어온다.
                _SHARED_CUBE_STATES.clear()
                _SHARED_CUBE_STATES.update(cube_states or {})

                # 일반 target zone occupancy만 들어온다.
                _SHARED_ZONE_OBJECTS.clear()
                _SHARED_ZONE_OBJECTS.update(zone_objects or {})

                # PPA ZoneFree 전용 dummy 정보
                _SHARED_DUMMY_STATES.clear()
                _SHARED_DUMMY_STATES.update(dummy_states or {})

                _SHARED_DUMMY_ZONE_OBJECTS.clear()
                _SHARED_DUMMY_ZONE_OBJECTS.update(dummy_zone_objects or {})

                _SHARED_ROBOT_STATES.clear()
                _SHARED_ROBOT_STATES.update(robot_states or {})
            except Exception as e:
                print(f"[swarm_robot] /sim_state parse error: {e}")

        node.create_subscription(
            String,
            "/sim_state",
            _on_sim_state,
            10,
            callback_group=cb_group,
        )

        for rid in range(1, TOTAL_ROBOTS + 1):
            def _make_cb(robot_id_for_cb: int):
                def _on_next_move(msg: String):
                    try:
                        data = json.loads(msg.data)
                        if not data.get("valid", False):
                            _SHARED_NEXT_MOVES.pop(robot_id_for_cb, None)
                            return
                        _SHARED_NEXT_MOVES[robot_id_for_cb] = data
                    except Exception as e:
                        print(
                            f"[swarm_robot] /robot_{robot_id_for_cb}/next_move "
                            f"parse error: {e}"
                        )
                return _on_next_move

            node.create_subscription(
                String,
                f"/robot_{rid}/next_move",
                _make_cb(rid),
                10,
                callback_group=cb_group,
            )

        # -------------------------------------------------------------
        # PPA help request subscriber
        # -------------------------------------------------------------
        help_topic = GLOBAL_CONFIG.get("topics", {}).get(
            "help_request",
            "/ppa/help_request",
        )

        def _on_help_request(msg: String):
            try:
                data = json.loads(msg.data)

                if data.get("type") != "CLEAR_ZONE_REQUEST":
                    return

                zone = data.get("zone")
                blocking_object = data.get("blocking_object")

                if zone is None or blocking_object is None:
                    print(f"[PPA HelpRequest] invalid request: {data}")
                    return

                key = f"{blocking_object}@{int(zone)}"

                data["zone"] = int(zone)
                data["blocking_object"] = str(blocking_object)
                data["active"] = True

                _SHARED_HELP_REQUESTS[key] = data

                print(f"[PPA HelpRequest:RECEIVED] key={key}, data={data}")

            except Exception as e:
                print(f"[PPA HelpRequest] parse error: {e}")

        node.create_subscription(
            String,
            help_topic,
            _on_help_request,
            10,
            callback_group=cb_group,
        )

        print(
            f"[swarm_robot] shared subscriptions initialized "
            f"(1 sim_state + {TOTAL_ROBOTS} next_move subs + help_request sub, "
            f"ReentrantCallbackGroup)"
        )

def ensure_swarm_context(agent, blackboard) -> dict:
    """
    각 agent마다 한 번만 publisher와 ctx dict을 준비한다.
    cube_states / next_moves는 모듈 레벨 dict의 reference를 공유한다.
    """
    if "__swarm_ctx" in blackboard:
        return blackboard["__swarm_ctx"]

    robot_id = robot_id_from_agent(agent)
    node = agent.ros_bridge.node

    # 공유 sub은 첫 호출 때 한 번만 생성 (모듈 레벨 1회)
    _init_shared_subscriptions(node)
    ctx = {
        "robot_id": robot_id,
        "cube_states": _SHARED_CUBE_STATES,
        "zone_objects": _SHARED_ZONE_OBJECTS,

        # PPA ZoneFree 전용 dummy 정보
        "dummy_states": _SHARED_DUMMY_STATES,
        "dummy_zone_objects": _SHARED_DUMMY_ZONE_OBJECTS,

        "robot_states": _SHARED_ROBOT_STATES,
        "next_moves": _SHARED_NEXT_MOVES,
        "help_requests": _SHARED_HELP_REQUESTS,
        "next_move_pub": node.create_publisher(
            String,
            f"/robot_{robot_id}/next_move",
            10,
        ),
        "help_request_pub": node.create_publisher(
            String,
            GLOBAL_CONFIG.get("topics", {}).get("help_request", "/ppa/help_request"),
            10,
        ),
    }
    blackboard["__swarm_ctx"] = ctx

    print(
        f"[swarm_robot] context initialized for robot_id={robot_id}, "
        f"GRID_SIZE={GRID_SIZE}, TOTAL_ROBOTS={TOTAL_ROBOTS}"
    )

    return ctx


def publish_next_move(agent, blackboard):
    """
    내가 이번 tick/cycle에서 수행하려는 후보 move를 ROS topic으로 공유한다.

    Topic:
        /robot_i/next_move

    Message:
        std_msgs/String(JSON)
    """
    ctx = ensure_swarm_context(agent, blackboard)

    robot_id = int(ctx["robot_id"])
    target_cube = blackboard.get("target_cube")
    current_zone = blackboard.get("cube_current_zone")
    closer_zone = blackboard.get("closer_zone")

    if target_cube is None or current_zone is None or closer_zone is None:
        return

    data = {
        "valid": True,
        "robot_id": robot_id,
        "target_cube": str(target_cube),
        "current_zone": int(current_zone),
        "closer_zone": int(closer_zone),
        "cost": 0,
    }

    msg = String()
    msg.data = json.dumps(data)

    ctx["next_move_pub"].publish(msg)

    # 자기 자신은 callback 지연 없이 local ctx에도 바로 반영
    ctx["next_moves"][robot_id] = data


def clear_next_move(agent, blackboard):
    """
    내 next_move 후보를 해제한다.
    """
    ctx = ensure_swarm_context(agent, blackboard)

    robot_id = int(ctx["robot_id"])

    data = {
        "valid": False,
        "robot_id": robot_id,
    }

    msg = String()
    msg.data = json.dumps(data)

    ctx["next_move_pub"].publish(msg)
    ctx["next_moves"].pop(robot_id, None)


def clear_assignment(agent, blackboard):
    """
    내 next_move와 local assignment를 함께 정리한다.
    """
    clear_next_move(agent, blackboard)

    for key in [
        "target_cube",
        "cube_current_zone",
        "closer_zone",
        "allocation_announce_count",

        # PPA-specific assignment keys
        "local_task_id",
        "task_type",
        "cube_type",
        "global_goal_zone",
        "destination_status",
        "blocking_object",
        "help_request_key",
        "parent_task_id",
        "requester_robot",
    ]:
        if key in blackboard:
            del blackboard[key]
            
def begin_post_execution_cooldown(blackboard) -> None:
    """
    Pick/Place execution이 끝난 직후 바로 다음 allocation으로 들어가지 않도록
    현재 robot의 local blackboard에 cooldown tick을 설정한다.

    이 cooldown은 winner 자신에게 적용된다.
    loser들은 blocked_by_robot의 winner next_move가 false가 된 뒤
    별도 blocked_wait_ticks로 cooldown을 가진다.
    """
    blackboard["post_execution_cooldown_ticks"] = POST_WINNER_COOLDOWN_TICKS


def find_contributable_cube(agent, blackboard):
    """
    현재 robot이 옮길 수 있는 cube와 closer_zone을 찾는다.

    추가된 핵심 로직:
        1. held_by/status가 있는 cube는 selection 대상에서 제외
        2. closer_zone 후보가 이미 다른 cube의 current zone이면 제외
        3. 자기 cube의 current zone은 점유 검사에서 예외 처리
    """
    ctx = ensure_swarm_context(agent, blackboard)

    robot_id = ctx["robot_id"]
    cube_states = ctx["cube_states"]
    reachable_zones = get_reachable_zones(robot_id)

    for cube_id, state in cube_states.items():
        # PPA rule:
        # dummy cube는 일반 contribution selection 대상이 아니다.
        # dummy는 ZoneFree 실패 → PublishHelpRequest 이후에만 helper task로 선택된다.
        if str(state.get("type", "target")).lower() == "dummy":
            continue
        # -------------------------------------------------------------
        # 0. 현재 cube가 다른 robot에게 들려 있으면 skip
        # -------------------------------------------------------------
        held_by = state.get("held_by", None)
        status = state.get("status", "idle")

        if held_by is not None:
            print(
                f"[find_contributable_cube] R{robot_id}: "
                f"skip {cube_id}, held_by=R{held_by}, status={status}"
            )
            continue

        if status in ["held", "moving", "picked"]:
            print(
                f"[find_contributable_cube] R{robot_id}: "
                f"skip {cube_id}, status={status}"
            )
            continue

        try:
            current = int(state["current"])
            goal = int(state["goal"])
        except Exception:
            continue
        if current not in reachable_zones:
            continue

        if current == goal:
            continue

        # -------------------------------------------------------------
        # 1. 다른 cube들이 이미 점유 중인 zone 계산
        #    단, 현재 옮기려는 자기 cube는 제외
        # -------------------------------------------------------------
        occupied_zones = set()

        for other_cube_id, other_state in cube_states.items():
            if other_cube_id == cube_id:
                continue

            other_held_by = other_state.get("held_by", None)
            other_status = other_state.get("status", "idle")

            # 다른 cube가 들려 있으면 실제 zone에 놓여 있는 상태가 아니므로
            # occupied zone으로 보지 않는다.
            if other_held_by is not None:
                continue

            if other_status in ["held", "moving", "picked"]:
                continue

            try:
                other_current = int(other_state["current"])
            except Exception:
                continue

            occupied_zones.add(other_current)

        # -------------------------------------------------------------
        # 2. 기존 contribution 판단
        # -------------------------------------------------------------
        current_dist = manhattan_distance(current, goal)

        candidate_zones = []

        for zone in reachable_zones:
            if zone == current:
                continue

            # ---------------------------------------------------------
            # 추가 핵심:
            # 이미 다른 cube가 있는 zone에는 place하지 않는다.
            # ---------------------------------------------------------
            if zone in occupied_zones:
                print(
                    f"[find_contributable_cube] R{robot_id}: "
                    f"skip candidate zone {zone} for {cube_id}, "
                    f"occupied by another cube"
                )
                continue

            dist = manhattan_distance(zone, goal)

            if dist < current_dist:
                candidate_zones.append((dist, zone))

        if not candidate_zones:
            continue

        candidate_zones.sort()
        closer_zone = candidate_zones[0][1]

        return cube_id, current, closer_zone

    return None

# ---------------------------------------------------------------------
# Conditions
# ---------------------------------------------------------------------
class AllocationCheck(Node):
    """
    /robot_i/next_move 후보들을 보고 이번 cycle에서 실제 실행할 robot을 결정한다.

    디버깅용 단순 정책:
        conflict group 안에서 robot_id가 가장 낮은 robot이 winner.

    Conflict 기준:
        1. 같은 target_cube를 목표로 함
        2. 같은 current_zone에서 pick하려 함
        3. 같은 closer_zone에 place하려 함

    Winner:
        SUCCESS 반환 → Reach/Pick/Place 실행

    Loser:
        내 next_move와 local assignment를 clear
        blocked_by_robot에 winner 기록
        RUNNING 반환 → winner가 끝날 때까지 SelectContributableCube에서 대기
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Condition"
        self.robot_id = robot_id_from_agent(agent)
        self.neighbors = get_neighbor_robots(self.robot_id)

        print(f"[AllocationCheck] R{self.robot_id} neighbors={self.neighbors}")

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)

        my_cube = blackboard.get("target_cube")
        my_current = blackboard.get("cube_current_zone")
        my_closer = blackboard.get("closer_zone")

        if my_cube is None or my_current is None or my_closer is None:
            print(
                f"[AllocationCheck] R{self.robot_id}: missing assignment "
                f"cube={my_cube}, current={my_current}, closer={my_closer}"
            )

            self.status = Status.FAILURE
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        my_current = int(my_current)
        my_closer = int(my_closer)

        # -------------------------------------------------------------
        # 1. 내 후보 next_move publish
        # -------------------------------------------------------------
        publish_next_move(agent, blackboard)

        # -------------------------------------------------------------
        # 2. 다른 robot들의 next_move callback 수신 대기
        # -------------------------------------------------------------
        announce_key = "allocation_announce_count"
        announce_count = int(blackboard.get(announce_key, 0))

        if announce_count < ALLOCATION_ANNOUNCE_TICKS:
            blackboard[announce_key] = announce_count + 1

            print(
                f"[AllocationCheck] R{self.robot_id} announces "
                f"cube={my_cube}, current={my_current}, closer={my_closer}, "
                f"wait {announce_count + 1}/{ALLOCATION_ANNOUNCE_TICKS}"
            )

            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 3. 기존 방식으로 conflict group 구성
        # -------------------------------------------------------------
        conflict_robot_ids = [self.robot_id]
        conflict_reasons = {}

        for neighbor_id in self.neighbors:
            neighbor_move = ctx["next_moves"].get(neighbor_id)

            if neighbor_move is None:
                continue

            if not neighbor_move.get("valid", False):
                continue

            neighbor_cube = neighbor_move.get("target_cube")
            neighbor_current = neighbor_move.get("current_zone")
            neighbor_closer = neighbor_move.get("closer_zone")

            if neighbor_current is None or neighbor_closer is None:
                continue

            neighbor_current = int(neighbor_current)
            neighbor_closer = int(neighbor_closer)

            same_cube = str(neighbor_cube) == str(my_cube)
            same_current_zone = neighbor_current == my_current
            same_closer_zone = neighbor_closer == my_closer

            reasons = []

            if same_cube:
                reasons.append("same_cube")

            if same_current_zone:
                reasons.append("same_current_zone")

            if same_closer_zone:
                reasons.append("same_closer_zone")

            if reasons:
                conflict_robot_ids.append(int(neighbor_id))
                conflict_reasons[int(neighbor_id)] = {
                    "reasons": reasons,
                    "neighbor_cube": neighbor_cube,
                    "neighbor_current": neighbor_current,
                    "neighbor_closer": neighbor_closer,
                }

        conflict_robot_ids = sorted(set(conflict_robot_ids))
        winner_id = min(conflict_robot_ids)

        # -------------------------------------------------------------
        # 4. 내가 winner이면 실행 허용
        # -------------------------------------------------------------
        if winner_id == self.robot_id:
            blackboard[announce_key] = 0

            if len(conflict_robot_ids) > 1:
                print(
                    f"[AllocationCheck] R{self.robot_id} wins allocation: "
                    f"cube={my_cube}, current={my_current}, closer={my_closer}, "
                    f"group={conflict_robot_ids}, reasons={conflict_reasons}"
                )
            else:
                print(
                    f"[AllocationCheck] R{self.robot_id} no conflict: "
                    f"cube={my_cube}, current={my_current}, closer={my_closer}"
                )

            self.status = Status.SUCCESS
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 5. 내가 loser이면 winner 끝날 때까지 blocked
        # -------------------------------------------------------------
        print(
            f"[AllocationCheck] R{self.robot_id} loses allocation: "
            f"winner=R{winner_id}, cube={my_cube}, "
            f"current={my_current}, closer={my_closer}, "
            f"group={conflict_robot_ids}, reasons={conflict_reasons}"
        )

        clear_assignment(agent, blackboard)

        blackboard["blocked_by_robot"] = int(winner_id)
        blackboard["blocked_wait_ticks"] = 0

        self.status = Status.RUNNING
        blackboard[self.name] = {
            "status": self.status,
            "is_expanded": False,
        }
        return self.status


# ---------------------------------------------------------------------
# Actions
# ---------------------------------------------------------------------
class SelectContributableCube(Node):
    """
    Local contribution-selection node.

    핵심:
        - 기존 assignment가 있으면 그대로 유지해서 뒤쪽 BT가 진행되게 한다.
        - HelpRequest가 있으면 blocked 상태여도 helper candidate로 재진입한다.
        - HelpRequest가 없을 때만 기존 blocked_by_robot 대기 로직을 탄다.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)

        # -------------------------------------------------------------
        # 0. 이미 선택한 작업이 있으면 재선택하지 않고 유지
        # -------------------------------------------------------------
        if (
            "target_cube" in blackboard
            and "cube_current_zone" in blackboard
            and "closer_zone" in blackboard
        ):
            target_cube = str(blackboard.get("target_cube"))
            closer_zone = _as_int(blackboard.get("closer_zone"))

            if closer_zone is None:
                clear_assignment(agent, blackboard)

                self.status = Status.RUNNING
                blackboard[self.name] = {
                    "status": self.status,
                    "is_expanded": False,
                }
                return self.status

            robot_state = ctx.get("robot_states", {}).get(str(self.robot_id), {})
            robot_status = (
                str(robot_state.get("status", "UNKNOWN")).upper()
                if isinstance(robot_state, dict)
                else "UNKNOWN"
            )
            holding = robot_state.get("holding") if isinstance(robot_state, dict) else None

            # ---------------------------------------------------------
            # Safe completion cleanup
            # ---------------------------------------------------------
            # Place._interpret_result()가 실행되기 전에 다음 tick에서 ItemAt이
            # 먼저 SUCCESS를 내면 Place 노드까지 내려가지 못해서 assignment가
            # 남을 수 있다.
            #
            # 따라서 다음 조건을 모두 만족할 때만 완료로 보고 정리한다.
            #   1. object가 실제 zone_objects / dummy_zone_objects에 놓여 있음
            #   2. robot이 IDLE 상태임
            #   3. robot이 더 이상 target object를 holding 중이 아님
            #
            # 이 조건이면 free-form에서처럼 Place/Home sequence가 끝난 뒤의
            # 안정 상태에 가깝다.
            # ---------------------------------------------------------
            if (
                robot_status == "IDLE"
                and (holding is None or str(holding) != target_cube)
                and _object_physically_at_zone(ctx, target_cube, closer_zone)
            ):
                task_type = blackboard.get("task_type")
                help_request_key = blackboard.get("help_request_key")

                if task_type == "CLEAR_ZONE" and help_request_key:
                    _SHARED_HELP_REQUESTS.pop(str(help_request_key), None)
                    print(
                        f"[SelectContributableCube:DONE] R{self.robot_id}: "
                        f"clear help_request={help_request_key}"
                    )

                print(
                    f"[SelectContributableCube:DONE] R{self.robot_id}: "
                    f"{target_cube} physically placed at {closer_zone}, "
                    f"robot_status={robot_status}, holding={holding}; "
                    f"clear assignment"
                )

                begin_post_execution_cooldown(blackboard)
                clear_assignment(agent, blackboard)

                self.status = Status.RUNNING
                blackboard[self.name] = {
                    "status": self.status,
                    "is_expanded": False,
                }
                return self.status

            publish_next_move(agent, blackboard)

            print(
                f"[SelectContributableCube] R{self.robot_id}: "
                f"keep existing assignment "
                f"{blackboard['target_cube']} "
                f"{blackboard['cube_current_zone']} -> "
                f"{blackboard['closer_zone']}, "
                f"status={robot_status}, holding={holding}"
            )

            self.status = Status.SUCCESS
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status
        # -------------------------------------------------------------
        # 1. HelpRequest 기반 CLEAR_ZONE task 우선 처리
        # -------------------------------------------------------------
        # blocked_by_robot 상태여도 help task를 처리할 수 있으면
        # blocked 상태를 깨고 다시 AllocationCheck로 들어가게 한다.
        help_task = _find_help_request_task(agent, blackboard)

        if help_task is not None:
            blackboard.pop("blocked_by_robot", None)
            blackboard.pop("blocked_wait_ticks", None)

            blackboard["help_request_key"] = help_task["help_request_key"]
            blackboard["local_task_id"] = help_task["local_task_id"]
            blackboard["task_type"] = help_task["task_type"]

            blackboard["target_cube"] = help_task["cube_id"]
            blackboard["cube_current_zone"] = int(help_task["cube_current_zone"])
            blackboard["closer_zone"] = int(help_task["desired_zone"])

            blackboard["cube_type"] = help_task.get("cube_type", "dummy")
            blackboard["parent_task_id"] = help_task.get("parent_task_id")
            blackboard["requester_robot"] = help_task.get("requester_robot")

            publish_next_move(agent, blackboard)

            print(
                f"[SelectContributableCube:HELP] R{self.robot_id}: "
                f"{blackboard['task_type']} "
                f"{blackboard['target_cube']} "
                f"{blackboard['cube_current_zone']} -> "
                f"{blackboard['closer_zone']} "
                f"from help_request={blackboard['help_request_key']}"
            )

            self.status = Status.SUCCESS
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 2. post execution cooldown
        # -------------------------------------------------------------
        post_cooldown = int(blackboard.get("post_execution_cooldown_ticks", 0))

        if post_cooldown > 0:
            blackboard["post_execution_cooldown_ticks"] = post_cooldown - 1
            clear_next_move(agent, blackboard)

            print(
                f"[SelectContributableCube] R{self.robot_id}: "
                f"post execution cooldown {post_cooldown} tick(s) remaining"
            )

            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 3. AllocationCheck에서 패배한 robot은 winner가 끝날 때까지 대기
        # -------------------------------------------------------------
        blocked_by = blackboard.get("blocked_by_robot")

        if blocked_by is not None:
            blocked_by = int(blocked_by)
            winner_move = ctx["next_moves"].get(blocked_by)

            if winner_move is not None and winner_move.get("valid", False):
                clear_next_move(agent, blackboard)

                print(
                    f"[SelectContributableCube] R{self.robot_id} blocked by "
                    f"R{blocked_by}, waiting for winner to finish..."
                )

                self.status = Status.RUNNING
                blackboard[self.name] = {
                    "status": self.status,
                    "is_expanded": False,
                }
                return self.status

            wait_key = "blocked_wait_ticks"
            wait_ticks = int(blackboard.get(wait_key, 0))

            if wait_ticks < POST_WINNER_COOLDOWN_TICKS:
                blackboard[wait_key] = wait_ticks + 1
                clear_next_move(agent, blackboard)

                print(
                    f"[SelectContributableCube] R{self.robot_id} blocked by "
                    f"R{blocked_by}, post-winner cooldown "
                    f"{wait_ticks + 1}/{POST_WINNER_COOLDOWN_TICKS}"
                )

                self.status = Status.RUNNING
                blackboard[self.name] = {
                    "status": self.status,
                    "is_expanded": False,
                }
                return self.status

            blackboard.pop("blocked_by_robot", None)
            blackboard.pop(wait_key, None)

            clear_next_move(agent, blackboard)

            print(
                f"[SelectContributableCube] R{self.robot_id}: "
                f"unblocked from R{blocked_by}, retry next tick"
            )

            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 4. sim_state 없으면 대기
        # -------------------------------------------------------------
        if not ctx["cube_states"]:
            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 5. 일반 target cube 선택
        # -------------------------------------------------------------
        found = find_contributable_cube(agent, blackboard)

        if found is None:
            self.status = Status.FAILURE
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        cube_id, current_zone, closer_zone = found

        blackboard["target_cube"] = cube_id
        blackboard["cube_current_zone"] = int(current_zone)
        blackboard["closer_zone"] = int(closer_zone)

        publish_next_move(agent, blackboard)

        print(
            f"[SelectContributableCube] R{self.robot_id}: "
            f"{cube_id} {current_zone} -> {closer_zone}"
        )

        self.status = Status.SUCCESS
        blackboard[self.name] = {
            "status": self.status,
            "is_expanded": False,
        }
        return self.status    
class ClearPlannedMove(Node):
    """
    내 next_move와 local assignment를 해제하는 노드.

    현재 high-level IdenticalBT에서는 기본적으로 사용하지 않는다.
    필요할 경우 XML에 <ClearPlannedMove/>를 넣어 수동으로 assignment를 지울 수 있다.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        clear_assignment(agent, blackboard)

        print(f"[ClearPlannedMove] R{self.robot_id}: cleared next_move")

        self.status = Status.SUCCESS
        blackboard[self.name] = {
            "status": self.status,
            "is_expanded": False,
        }
        return self.status


class Reach(Node):
    """
    Semantic Reach node.

    실제 ROS action을 보내지 않는다.
    Pick/Place action 내부 low-level sequence가 실제 reach를 수행한다.
    """

    def __init__(self, name, agent, zone=None):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)
        self.zone_key = normalize_xml_var(zone or "cube_current_zone")

    async def run(self, agent, blackboard):
        zone = blackboard.get(self.zone_key)

        if zone is None:
            print(f"[Reach:SEMANTIC] R{self.robot_id}: missing {self.zone_key}")

            self.status = Status.FAILURE
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        print(f"[Reach:SEMANTIC] R{self.robot_id}: target zone {zone}")

        self.status = Status.SUCCESS
        blackboard[self.name] = {
            "status": self.status,
            "is_expanded": False,
        }
        return self.status


class Pick(ActionWithROSAction):
    """
    BTPick action 호출.

    XML:
        <Pick cube="{target_cube}"/>

    실제 goal:
        BTPick(robot_id, zone_id=cube_current_zone)
    """

    def __init__(self, name, agent, cube=None):
        super().__init__(
            name,
            agent,
            (BTPick, "/bt/pick"),
        )

        self.robot_id = robot_id_from_agent(agent)
        self.cube_key = normalize_xml_var(cube or "target_cube")

    def _build_goal(self, agent, blackboard):
        zone = blackboard.get("cube_current_zone")
        cube = blackboard.get(self.cube_key)

        if zone is None or cube is None:
            print(
                f"[Pick] R{self.robot_id}: missing cube_current_zone "
                f"or {self.cube_key}"
            )
            return None

        goal = BTPick.Goal()
        goal.robot_id = int(self.robot_id)
        goal.zone_id = int(zone)

        print(f"[Pick] R{self.robot_id}: pick {cube} at zone {zone}")
        return goal

    def _on_running(self, agent, blackboard):
        return Status.RUNNING

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        cube = blackboard.get(self.cube_key)
        zone = blackboard.get("cube_current_zone")

        ok = (
            status_code == GoalStatus.STATUS_SUCCEEDED
            and bool(getattr(result, "success", False))
        )

        if ok:
            print(f"[Pick:SUCCESS] R{self.robot_id}: picked {cube} at zone {zone}")
            return Status.SUCCESS

        msg = getattr(result, "message", "")
        print(f"[Pick:FAIL] R{self.robot_id}: {cube} at zone {zone}, msg={msg}")

        if msg == "FAIL_BUSY":
            print(f"[Pick:BUSY] R{self.robot_id}: keep assignment and retry later")
            return Status.RUNNING

        begin_post_execution_cooldown(blackboard)
        clear_assignment(agent, blackboard)

        return Status.FAILURE

class Place(ActionWithROSAction):
    """
    BTPlace action 호출.

    XML:
        <Place zone="{closer_zone}"/>

    실제 goal:
        BTPlace(robot_id, zone_id=closer_zone)

    중요:
        Place가 SUCCESS 되면 해당 robot의 next_move와 local assignment를 clear한다.
        기존 ReturnHome 노드가 하던 assignment clear 역할을 여기서 수행한다.
    """

    def __init__(self, name, agent, zone=None, cube=None, **kwargs):
        super().__init__(
            name,
            agent,
            (BTPlace, "/bt/place"),
        )

        self.robot_id = robot_id_from_agent(agent)
        self.zone_key = normalize_xml_var(zone or "closer_zone")
        self.cube_key = normalize_xml_var(cube or "target_cube")

    def _build_goal(self, agent, blackboard):
        zone = blackboard.get(self.zone_key)
        cube = blackboard.get(getattr(self, "cube_key", "target_cube"))

        if zone is None or cube is None:
            print(f"[Place] R{self.robot_id}: missing {self.zone_key} or target_cube")
            return None

        goal = BTPlace.Goal()
        goal.robot_id = int(self.robot_id)
        goal.zone_id = int(zone)

        print(f"[Place] R{self.robot_id}: place {cube} -> zone {zone}")
        return goal

    def _on_running(self, agent, blackboard):
        return Status.RUNNING

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        cube = blackboard.get(getattr(self, "cube_key", "target_cube"))
        zone = blackboard.get(self.zone_key)

        ok = (
            status_code == GoalStatus.STATUS_SUCCEEDED
            and bool(getattr(result, "success", False))
        )

        if ok:
            print(f"[Place:SUCCESS] R{self.robot_id}: placed {cube} -> zone {zone}")

            # PPA CLEAR_ZONE helper task가 성공하면 help request queue에서 제거한다.
            task_type = blackboard.get("task_type")
            help_request_key = blackboard.get("help_request_key")

            if task_type == "CLEAR_ZONE" and help_request_key:
                _SHARED_HELP_REQUESTS.pop(str(help_request_key), None)
                print(
                    f"[PPA CLEAR_ZONE DONE] "
                    f"help_request={help_request_key}"
                )

            # Place/Home sequence가 끝난 직후 바로 다음 allocation으로 들어가지 않고
            # topic/sim_state 정리 시간을 확보한다.
            begin_post_execution_cooldown(blackboard)
            clear_assignment(agent, blackboard)

            return Status.SUCCESS
        msg = getattr(result, "message", "")
        print(f"[Place:FAIL] R{self.robot_id}: {cube} -> zone {zone}, msg={msg}")

        if msg == "FAIL_BUSY":
            print(f"[Place:BUSY] R{self.robot_id}: keep assignment and retry later")
            return Status.RUNNING

        begin_post_execution_cooldown(blackboard)
        clear_assignment(agent, blackboard)

        return Status.FAILURE
# =====================================================================
# PPA-specific compatibility/runtime nodes
# =====================================================================
# PPA_IdenticalBT.xml contains condition-driven nodes that do not exist in
# the free-form scenario.  The implementations below keep the free-form ROS
# execution path (Reach/Pick/Place) but add the PPA layer:
#   - explicit sim-state update node
#   - goal/item/zone/holding/robot condition checks
#   - help-request publishing for failed preconditions
#   - optional target selection from ppa_targets.json



def _resolve_attr(value: Any, blackboard, default=None):
    """Resolve BT.CPP-style blackboard tokens such as '{target_cube}'."""
    if value is None:
        return default
    if isinstance(value, str):
        stripped = value.strip()
        if stripped.startswith("{") and stripped.endswith("}"):
            return blackboard.get(stripped[1:-1], default)
    return value


def _as_int(value, default=None):
    try:
        if value is None:
            return default
        return int(value)
    except Exception:
        return default


def _cube_current_zone(state: dict):
    for key in ["current", "current_zone", "zone", "from_zone"]:
        if key in state and state[key] is not None:
            return _as_int(state[key])
    return None


def _cube_goal_zone(state: dict):
    for key in ["goal", "goal_zone", "to_zone"]:
        if key in state and state[key] is not None:
            return _as_int(state[key])
    return None


def _cube_type(state: dict) -> str:
    return str(state.get("type") or state.get("cube_type") or "target")


def _state_for_cube(cube_states: dict, cube_id: str):
    if cube_id in cube_states:
        return cube_states[cube_id]
    if str(cube_id) in cube_states:
        return cube_states[str(cube_id)]
    return None

def _state_for_object(ctx: dict, object_id: str):
    """
    target cube와 dummy cube를 모두 찾는 resolver.

    일반 target:
        ctx["cube_states"]

    dummy:
        ctx["dummy_states"]

    PPA ProblemSolvingBT의 ItemAt / helper task 완료 판단은
    target과 dummy 둘 다 처리해야 한다.
    """
    state = _state_for_cube(ctx.get("cube_states", {}), object_id)

    if state is not None:
        return state

    state = _state_for_cube(ctx.get("dummy_states", {}), object_id)

    if state is not None:
        return state

    return None
def _object_physically_at_zone(ctx: dict, object_id: str, zone: int) -> bool:
    """
    object가 실제로 zone에 놓여 있는지 확인한다.

    cube_states.current만 보면 로봇이 들고 이동 중일 때도 closer_zone처럼 보일 수 있으므로,
    실제 점유 테이블인 zone_objects / dummy_zone_objects를 기준으로 본다.
    """
    object_id = str(object_id)
    zone_key = str(int(zone))

    zone_objects = ctx.get("zone_objects", {}) or {}
    dummy_zone_objects = ctx.get("dummy_zone_objects", {}) or {}

    obj = zone_objects.get(zone_key)
    if obj is None:
        obj = zone_objects.get(int(zone))

    if obj is not None and str(obj) == object_id:
        return True

    dummy_obj = dummy_zone_objects.get(zone_key)
    if dummy_obj is None:
        dummy_obj = dummy_zone_objects.get(int(zone))

    if dummy_obj is not None and str(dummy_obj) == object_id:
        return True

    return False

def _zone_occupied_by_other_object(ctx: dict, zone: int, moving_object: str | None = None) -> bool:
    """
    HelpRequest를 처리하는 helper destination 선택용 점유 검사.

    주의:
        일반 SelectContributableCube에서는 dummy를 보지 않는다.
        이 함수는 help-request 이후에만 쓰이므로 dummy를 봐도 된다.
    """
    zone_objects = ctx.get("zone_objects", {}) or {}

    obj = zone_objects.get(str(zone))
    if obj is None:
        obj = zone_objects.get(zone)

    if obj not in [None, "", "none", "None"]:
        if moving_object is None or str(obj) != str(moving_object):
            return True

    dummy_zone_objects = ctx.get("dummy_zone_objects", {}) or {}

    dummy_obj = dummy_zone_objects.get(str(zone))
    if dummy_obj is None:
        dummy_obj = dummy_zone_objects.get(zone)

    if dummy_obj not in [None, "", "none", "None"]:
        if moving_object is None or str(dummy_obj) != str(moving_object):
            return True
    # -------------------------------------------------------------
    # 다른 robot이 이미 계획한 next cell / reserved cell은 피한다.
    #
    # 예:
    #   R3: C2 4 -> 7
    #   R2: D1을 치우면서 7에 놓으면 R3가 place를 못함.
    #
    # 따라서 helper destination은 다른 robot의 closer_zone,
    # 가능하면 current_zone도 피한다.
    # -------------------------------------------------------------
    next_moves = ctx.get("next_moves", {}) or {}

    for _, move in next_moves.items():
        if not isinstance(move, dict):
            continue

        if not move.get("valid", False):
            continue

        move_target = move.get("target_cube")
        move_current = move.get("current_zone")
        move_closer = move.get("closer_zone")

        # 지금 옮기는 dummy 자신의 move는 제외
        if moving_object is not None and str(move_target) == str(moving_object):
            continue

        try:
            if move_closer is not None and int(move_closer) == int(zone):
                return True
        except Exception:
            pass

        try:
            if move_current is not None and int(move_current) == int(zone):
                return True
        except Exception:
            pass
    cube_states = ctx.get("cube_states", {}) or {}

    for cube_id, state in cube_states.items():
        if moving_object is not None and str(cube_id) == str(moving_object):
            continue

        if not isinstance(state, dict):
            continue

        if state.get("held_by") is not None:
            continue

        if state.get("status") in ["held", "moving", "picked"]:
            continue

        current = _cube_current_zone(state)

        if current is not None and int(current) == int(zone):
            return True

    return False

def _select_clear_zone_destination(
    *,
    robot_id: int,
    ctx: dict,
    blocking_object: str,
    blocked_zone: int,
) -> int | None:
    """
    HelpRequest를 받은 robot이 dummy/blocking object를 어디로 치울지 결정한다.

    조건:
        - helper robot이 reachable한 zone 중에서 선택
        - blocked_zone은 제외
        - 다른 cube/object가 이미 있는 zone은 제외
        - 가능하면 가장 가까운 free zone 선택

    지금은 deterministic하게 가장 작은 distance, 그다음 zone id 순으로 선택한다.
    """
    reachable = get_reachable_zones(robot_id)

    if int(blocked_zone) not in reachable:
        return None

    candidates = []

    for zone in reachable:
        zone = int(zone)

        if zone == int(blocked_zone):
            continue

        if _zone_occupied_by_other_object(
            ctx,
            zone,
            moving_object=blocking_object,
        ):
            continue

        dist = manhattan_distance(int(blocked_zone), zone)
        candidates.append((dist, zone))

    if not candidates:
        return None

    candidates.sort()
    return int(candidates[0][1])


def _find_help_request_task(agent, blackboard):
    """
    PPA help request queue에서 현재 robot이 수행 가능한 CLEAR_ZONE task를 찾는다.

    핵심 의도:
        - dummy cube는 일반 contribution selection에서는 보이지 않는다.
        - dummy cube는 ZoneFree 실패 후 PublishHelpRequest를 통해서만 task화된다.
        - help request를 받은 robot 중 blocked_zone을 reachable한 robot만 contribute 가능하다.
    """
    ctx = ensure_swarm_context(agent, blackboard)

    robot_id = int(ctx["robot_id"])
    help_requests = ctx.get("help_requests", {})

    if not help_requests:
        return None

    for key, req in list(help_requests.items()):
        if not req.get("active", False):
            continue

        if req.get("type") != "CLEAR_ZONE_REQUEST":
            continue

        blocked_zone = _as_int(req.get("zone"))
        blocking_object = req.get("blocking_object")

        if blocked_zone is None or blocking_object is None:
            continue

        blocking_object = str(blocking_object)

        reachable = get_reachable_zones(robot_id)

        # 이 robot이 blocking object의 zone에 접근할 수 없으면 helper가 될 수 없다.
        if int(blocked_zone) not in reachable:
            continue

        # blocking object가 실제로 아직 그 zone에 있는지 확인.
        cube_state = _state_for_cube(ctx.get("dummy_states", {}), blocking_object)

        if isinstance(cube_state, dict):
            current = _cube_current_zone(cube_state)

            # current == -1 은 robot이 들고 있거나 위치가 애매한 이동 중 상태로 본다.
            # 이 경우 help request를 지우면 안 된다.
            if current is not None and int(current) != -1 and int(current) != int(blocked_zone):
                # 이미 blocked zone에서 치워진 help request는 비활성화
                req["active"] = False
                help_requests.pop(key, None)
                continue

        desired_zone = _select_clear_zone_destination(
            robot_id=robot_id,
            ctx=ctx,
            blocking_object=blocking_object,
            blocked_zone=int(blocked_zone),
        )

        if desired_zone is None:
            continue

        local_task_id = (
            f"clear_{blocking_object}_from_{blocked_zone}"
            f"_to_{desired_zone}_by_R{robot_id}"
        )

        return {
            "help_request_key": key,
            "local_task_id": local_task_id,
            "task_type": "CLEAR_ZONE",
            "cube_id": blocking_object,
            "cube_current_zone": int(blocked_zone),
            "desired_zone": int(desired_zone),
            "cube_type": "dummy",
            "parent_task_id": req.get("parent_task_id"),
            "requester_robot": req.get("requester_robot"),
        }

    return None


def _clear_help_request_if_needed(blackboard):
    """
    CLEAR_ZONE task가 성공적으로 끝났을 때 help request queue에서 제거한다.
    """
    help_request_key = blackboard.get("help_request_key")

    if help_request_key:
        _SHARED_HELP_REQUESTS.pop(str(help_request_key), None)


class AllGoalsSatisfied(Node):
    """
    Root-level completion condition.

    SUCCESS only when every non-dummy cube in /sim_state has current == goal.
    If sim_state is not available yet, return FAILURE so the BT continues.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Condition"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        cube_states = ctx.get("cube_states", {})

        if not cube_states:
            self.status = Status.FAILURE
            return self.status

        target_count = 0
        for cube_id, state in cube_states.items():
            if not isinstance(state, dict):
                continue
            if _cube_type(state) == "dummy":
                continue
            current = _cube_current_zone(state)
            goal = _cube_goal_zone(state)
            if goal is None:
                continue
            target_count += 1
            if current != goal:
                self.status = Status.FAILURE
                return self.status

        self.status = Status.SUCCESS if target_count > 0 else Status.FAILURE
        if self.status == Status.SUCCESS:
            print(f"[AllGoalsSatisfied] R{self.robot_id}: all target cubes reached goals")
        return self.status



class ItemAt(Node):
    def __init__(self, name, agent, cube=None, zone=None):
        super().__init__(name)
        self.type = "Condition"
        self.cube = cube
        self.zone = zone
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        cube = str(_resolve_attr(self.cube, blackboard, blackboard.get("target_cube")))
        zone = _as_int(_resolve_attr(self.zone, blackboard, blackboard.get("closer_zone")))

        state = _state_for_object(ctx, cube)
        current = _cube_current_zone(state) if isinstance(state, dict) else None

        self.status = Status.SUCCESS if zone is not None and current == zone else Status.FAILURE
        return self.status

class ZoneFree(Node):
    def __init__(self, name, agent, zone=None):
        super().__init__(name)
        self.type = "Condition"
        self.zone = zone
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        zone = _as_int(_resolve_attr(self.zone, blackboard, blackboard.get("closer_zone")))
        target_cube = str(blackboard.get("target_cube"))

        if zone is None:
            self.status = Status.FAILURE
            return self.status

        # -------------------------------------------------------------
        # 1. 일반 target cube occupancy 확인
        # -------------------------------------------------------------
        zone_objects = ctx.get("zone_objects", {})
        obj = zone_objects.get(str(zone), None)
        if obj is None:
            obj = zone_objects.get(zone, None)

        if obj not in [None, "", "none", "None"]:
            if str(obj) != target_cube:
                blackboard["blocking_object"] = obj
                self.status = Status.FAILURE
                return self.status

        # -------------------------------------------------------------
        # 2. PPA 전용 dummy occupancy 확인
        #    dummy는 오직 ZoneFree에서만 보인다.
        # -------------------------------------------------------------
        dummy_zone_objects = ctx.get("dummy_zone_objects", {})
        dummy_obj = dummy_zone_objects.get(str(zone), None)
        if dummy_obj is None:
            dummy_obj = dummy_zone_objects.get(zone, None)

        if dummy_obj not in [None, "", "none", "None"]:
            if str(dummy_obj) != target_cube:
                blackboard["blocking_object"] = dummy_obj
                print(
                    f"[ZoneFree] R{self.robot_id}: zone {zone} blocked by dummy {dummy_obj}"
                )
                self.status = Status.FAILURE
                return self.status

        # -------------------------------------------------------------
        # 3. fallback: target cube_states 기반 확인
        #    여기서는 dummy_states를 절대 보지 않는다.
        # -------------------------------------------------------------
        for cube_id, state in ctx.get("cube_states", {}).items():
            if str(cube_id) == target_cube:
                continue
            if not isinstance(state, dict):
                continue
            if state.get("held_by") is not None or state.get("status") in ["held", "moving", "picked"]:
                continue
            if _cube_current_zone(state) == zone:
                blackboard["blocking_object"] = cube_id
                self.status = Status.FAILURE
                return self.status

        blackboard.pop("blocking_object", None)
        self.status = Status.SUCCESS
        return self.status

class PublishHelpRequest(Node):
    def __init__(self, name, agent, robot=None, zone=None):
        super().__init__(name)
        self.type = "Action"
        self.robot = robot
        self.zone = zone
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        robot = _as_int(_resolve_attr(self.robot, blackboard, self.robot_id), self.robot_id)
        zone = _as_int(_resolve_attr(self.zone, blackboard, blackboard.get("closer_zone")))
        data = {
            "type": "CLEAR_ZONE_REQUEST",
            "requester_robot": int(robot),
            "zone": zone,
            "blocking_object": blackboard.get("blocking_object"),
            "parent_task_id": blackboard.get("local_task_id"),
            "target_cube": blackboard.get("target_cube"),
        }
        msg = String()
        msg.data = json.dumps(data)
        ctx["help_request_pub"].publish(msg)
        blackboard["help_requested"] = data
        print(f"[PublishHelpRequest] {data}")
        self.status = Status.SUCCESS
        return self.status


class IsHolding(Node):
    def __init__(self, name, agent, robot=None, cube=None):
        super().__init__(name)
        self.type = "Condition"
        self.robot = robot
        self.cube = cube
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        robot = _resolve_attr(self.robot, blackboard, self.robot_id)
        cube = str(_resolve_attr(self.cube, blackboard, blackboard.get("target_cube")))
        state = ctx.get("robot_states", {}).get(str(robot), {})
        if not state:
            state = ctx.get("robot_states", {}).get(_as_int(robot), {})
        holding = state.get("holding") if isinstance(state, dict) else None
        if holding is None:
            holding = blackboard.get("holding")
        self.status = Status.SUCCESS if holding is not None and str(holding) == cube else Status.FAILURE
        return self.status


class RobotAt(Node):
    def __init__(self, name, agent, robot=None, zone=None):
        super().__init__(name)
        self.type = "Condition"
        self.robot = robot
        self.zone = zone
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)
        robot = _resolve_attr(self.robot, blackboard, self.robot_id)
        zone = _as_int(_resolve_attr(self.zone, blackboard))
        state = ctx.get("robot_states", {}).get(str(robot), {})
        if not state:
            state = ctx.get("robot_states", {}).get(_as_int(robot), {})

        if isinstance(state, dict):
            current = _as_int(state.get("zone") or state.get("current_zone"))
            if current is not None and zone is not None and current == zone:
                self.status = Status.SUCCESS
                return self.status
            adjacent = state.get("adjacent_zones", []) or []
            try:
                if zone is not None and int(zone) in [int(z) for z in adjacent]:
                    self.status = Status.SUCCESS
                    return self.status
            except Exception:
                pass

        self.status = Status.FAILURE
        return self.status

