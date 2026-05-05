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
    "Reach",
    "Pick",
    "Place",
    "ClearPlannedMove",
]

CUSTOM_CONDITION_NODES = [
    "AllocationCheck",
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
_SHARED_NEXT_MOVES: dict = {}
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
                if cube_states:
                    # in-place 업데이트 — agent들이 같은 dict reference를 들고 있다
                    _SHARED_CUBE_STATES.clear()
                    _SHARED_CUBE_STATES.update(cube_states)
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

        print(
            f"[swarm_robot] shared subscriptions initialized "
            f"(1 sim_state + {TOTAL_ROBOTS} next_move subs, ReentrantCallbackGroup)"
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
        "cube_states": _SHARED_CUBE_STATES,   # 모든 agent가 같은 dict 본다
        "next_moves": _SHARED_NEXT_MOVES,     # 동일
        "next_move_pub": node.create_publisher(
            String,
            f"/robot_{robot_id}/next_move",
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

        current = int(state["current"])
        goal = int(state["goal"])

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

    역할:
        1. 현재 robot이 post execution cooldown 중이면 대기한다.
        2. AllocationCheck에서 패배한 robot이면 winner가 끝날 때까지 대기한다.
        3. winner가 끝난 뒤에도 몇 tick 더 기다려 topic/sim_state 정리 시간을 확보한다.
        4. 현재 robot이 기여 가능한 cube를 찾는다.
        5. 선택된 cube와 closer_zone을 blackboard에 기록한다.
        6. /robot_i/next_move로 후보 move를 publish한다.

    Writes:
        blackboard["target_cube"]
        blackboard["cube_current_zone"]
        blackboard["closer_zone"]
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)

        # -------------------------------------------------------------
        # 0. 내가 방금 execution을 끝낸 winner인 경우 cooldown
        # -------------------------------------------------------------
        post_cooldown = int(blackboard.get("post_execution_cooldown_ticks", 0))

        if post_cooldown > 0:
            blackboard["post_execution_cooldown_ticks"] = post_cooldown - 1

            # cooldown 중에는 next_move를 계속 invalid로 유지한다.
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
        # 1. AllocationCheck에서 패배한 robot은 winner가 끝날 때까지 대기
        # -------------------------------------------------------------
        blocked_by = blackboard.get("blocked_by_robot")

        if blocked_by is not None:
            blocked_by = int(blocked_by)
            winner_move = ctx["next_moves"].get(blocked_by)

            if winner_move is not None and winner_move.get("valid", False):
                # winner가 아직 실행 중이거나 next_move를 유지하고 있으면 대기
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

            # winner next_move가 false/없음이 된 뒤에도
            # topic/sim_state 정리 시간을 위해 몇 tick 더 대기한다.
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

            # cooldown이 끝났으면 blocked 상태 해제.
            # 단, 같은 tick에서 바로 새 후보를 찾지 않고 다음 tick부터 시작한다.
            print(
                f"[SelectContributableCube] R{self.robot_id}: "
                f"unblocked from R{blocked_by}, retry next tick"
            )

            if "blocked_by_robot" in blackboard:
                del blackboard["blocked_by_robot"]

            if wait_key in blackboard:
                del blackboard[wait_key]

            clear_next_move(agent, blackboard)

            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 2. sim_state가 아직 들어오지 않았으면 대기
        # -------------------------------------------------------------
        if not ctx["cube_states"]:
            self.status = Status.RUNNING
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 3. 이미 선택한 작업이 있으면 재선택하지 않고 유지
        # -------------------------------------------------------------
        if (
            "target_cube" in blackboard
            and "cube_current_zone" in blackboard
            and "closer_zone" in blackboard
        ):
            publish_next_move(agent, blackboard)

            print(
                f"[SelectContributableCube] R{self.robot_id}: "
                f"keep existing assignment "
                f"{blackboard['target_cube']} "
                f"{blackboard['cube_current_zone']} -> "
                f"{blackboard['closer_zone']}"
            )

            self.status = Status.SUCCESS
            blackboard[self.name] = {
                "status": self.status,
                "is_expanded": False,
            }
            return self.status

        # -------------------------------------------------------------
        # 4. 기여 가능한 cube 탐색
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

    def __init__(self, name, agent, zone=None):
        super().__init__(
            name,
            agent,
            (BTPlace, "/bt/place"),
        )

        self.robot_id = robot_id_from_agent(agent)
        self.zone_key = normalize_xml_var(zone or "closer_zone")

    def _build_goal(self, agent, blackboard):
        zone = blackboard.get(self.zone_key)
        cube = blackboard.get("target_cube")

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
        cube = blackboard.get("target_cube")
        zone = blackboard.get(self.zone_key)

        ok = (
            status_code == GoalStatus.STATUS_SUCCEEDED
            and bool(getattr(result, "success", False))
        )

        if ok:
            print(f"[Place:SUCCESS] R{self.robot_id}: placed {cube} -> zone {zone}")

            # Place/Home sequence가 끝난 직후 바로 다음 allocation으로 들어가지 않고
            # topic/sim_state 정리 시간을 확보한다.
            begin_post_execution_cooldown(blackboard)
            clear_assignment(agent, blackboard)

            return Status.SUCCESS

        msg = getattr(result, "message", "")
        print(f"[Place:FAIL] R{self.robot_id}: {cube} -> zone {zone}, msg={msg}")

        begin_post_execution_cooldown(blackboard)
        clear_assignment(agent, blackboard)

        return Status.FAILURE