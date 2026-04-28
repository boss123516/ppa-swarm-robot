"""
scenarios/swarm_robot/bt_nodes.py
=================================

py_bt_ros용 swarm_robot scenario 노드 정의.

역할:
    XML tag를 실제 Python BT node로 연결한다.

사용 XML 예:
    <ContributionCheck/>
    <FindContributableCube/>
    <AllocationCheck/>
    <Reach zone="{cube_current_zone}"/>
    <Pick cube="{target_cube}"/>
    <Reach zone="{closer_zone}"/>
    <Place zone="{closer_zone}"/>

중요 설계:
    - Reach는 semantic node다. 실제 ROS Action을 보내지 않는다.
    - 실제 이동은 Pick / Place 내부 low-level sequence가 담당한다.
    - Pick은 /bt/pick BTPick action을 호출한다.
    - Place는 /bt/place BTPlace action을 호출한다.
    - 각 py_bt_ros process는 하나의 robot namespace로 실행된다.
      예: --ns /robot_3 → robot_id = 3
"""

from __future__ import annotations

import json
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
# py_bt_ros XML tag 등록
# ---------------------------------------------------------------------
CUSTOM_ACTION_NODES = [
    "FindContributableCube",
    "Reach",
    "Pick",
    "Place",
    "ReturnHome",
    "ClearPlannedMove",
]

CUSTOM_CONDITION_NODES = [
    "ContributionCheck",
    "AllocationCheck",
]

BTNodeList.ACTION_NODES.extend(CUSTOM_ACTION_NODES)
BTNodeList.CONDITION_NODES.extend(CUSTOM_CONDITION_NODES)


# ---------------------------------------------------------------------
# Grid utility
# ---------------------------------------------------------------------
GRID_SIZE = 4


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
    4x4 zone grid, 3x3 robot grid 기준 reachable zones 계산.

    R1: [1,2,5,6]
    R2: [2,3,6,7]
    ...
    R9: [11,12,15,16]
    """
    d = grid_size
    robot_grid_size = d - 1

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
    row = (zone - 1) // grid_size
    col = (zone - 1) % grid_size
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
def ensure_swarm_context(agent, blackboard) -> dict:
    """
    각 py_bt_ros process 안에서 한 번만 ROS topic pub/sub을 생성한다.

    blackboard["__swarm_ctx"] 구조:
        {
            "robot_id": int,
            "cube_states": dict,
            "next_moves": dict,
            "next_move_pub": Publisher
        }
    """
    if "__swarm_ctx" in blackboard:
        return blackboard["__swarm_ctx"]

    robot_id = robot_id_from_agent(agent)
    node = agent.ros_bridge.node

    ctx = {
        "robot_id": robot_id,
        "cube_states": {},
        "next_moves": {},
        "next_move_pub": node.create_publisher(
            String,
            f"/robot_{robot_id}/next_move",
            10,
        ),
    }

    # /sim_state subscriber
    def _on_sim_state(msg: String):
        try:
            data = json.loads(msg.data)
            cube_states = data.get("cube_states", {})
            if cube_states:
                ctx["cube_states"] = cube_states
        except Exception as e:
            print(f"[swarm_robot] /sim_state parse error: {e}")

    node.create_subscription(
        String,
        "/sim_state",
        _on_sim_state,
        10,
    )

    # /robot_i/next_move subscribers
    for rid in range(1, 10):
        def _make_cb(robot_id_for_cb: int):
            def _on_next_move(msg: String):
                try:
                    data = json.loads(msg.data)

                    if not data.get("valid", False):
                        ctx["next_moves"].pop(robot_id_for_cb, None)
                        return

                    ctx["next_moves"][robot_id_for_cb] = data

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
        )

    blackboard["__swarm_ctx"] = ctx
    print(f"[swarm_robot] context initialized for robot_id={robot_id}")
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
        # MRTA cost는 나중에 MRTA 모듈에서 계산.
        # 지금은 topic 구조 검증용으로 0 고정.
        "cost": 0,
    }

    msg = String()
    msg.data = json.dumps(data)

    ctx["next_move_pub"].publish(msg)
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


def find_contributable_cube(agent, blackboard):
    """
    현재 robot이 옮길 수 있는 cube와 closer_zone을 찾는다.

    Returns:
        (cube_id, current_zone, closer_zone) 또는 None
    """
    ctx = ensure_swarm_context(agent, blackboard)
    robot_id = ctx["robot_id"]
    cube_states = ctx["cube_states"]
    reachable_zones = get_reachable_zones(robot_id)

    for cube_id, state in cube_states.items():
        current = int(state["current"])
        goal = int(state["goal"])

        if current not in reachable_zones:
            continue

        if current == goal:
            continue

        current_dist = manhattan_distance(current, goal)

        candidate_zones = []
        for zone in reachable_zones:
            if zone == current:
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
class ContributionCheck(Node):
    """
    현재 robot이 이번 decision cycle에서 기여 가능한지 검사.

    조건:
        1. 내 reachable zone에 cube가 있음
        2. 그 cube가 goal에 아직 도달하지 않음
        3. 내가 goal에 더 가까운 zone으로 옮길 수 있음

    추가:
        AllocationCheck에서 밀린 robot은 blocked_by_robot을 기록한다.
        blocked_by_robot의 next_move가 아직 valid이면 이 로봇은 재할당하지 않고 대기한다.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Condition"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)

        # AllocationCheck에서 패배한 로봇은 winner가 끝날 때까지 대기한다.
        blocked_by = blackboard.get("blocked_by_robot")
        if blocked_by is not None:
            blocked_by = int(blocked_by)
            winner_move = ctx["next_moves"].get(blocked_by)

            if winner_move is not None and winner_move.get("valid", False):
                print(
                    f"[ContributionCheck] R{self.robot_id} blocked by "
                    f"R{blocked_by}, waiting..."
                )
                self.status = Status.RUNNING
                blackboard[self.name] = {"status": self.status, "is_expanded": False}
                return self.status

            # winner next_move가 아직 callback으로 안 들어왔거나,
            # clear 반영 타이밍이 애매할 수 있으므로 최소 몇 tick 더 대기한다.
            wait_key = "blocked_wait_ticks"
            wait_ticks = int(blackboard.get(wait_key, 0))

            if wait_ticks < 2:
                blackboard[wait_key] = wait_ticks + 1
                print(
                    f"[ContributionCheck] R{self.robot_id} blocked by "
                    f"R{blocked_by}, grace wait {wait_ticks + 1}/2"
                )
                self.status = Status.RUNNING
                blackboard[self.name] = {"status": self.status, "is_expanded": False}
                return self.status

            print(
                f"[ContributionCheck] R{self.robot_id}: "
                f"unblocked from R{blocked_by}"
            )
            if "blocked_by_robot" in blackboard:
                del blackboard["blocked_by_robot"]
            if wait_key in blackboard:
                del blackboard[wait_key]

        if not ctx["cube_states"]:
            self.status = Status.RUNNING
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        found = find_contributable_cube(agent, blackboard)

        if found is None:
            self.status = Status.FAILURE
        else:
            self.status = Status.SUCCESS

        blackboard[self.name] = {"status": self.status, "is_expanded": False}
        return self.status


class AllocationCheck(Node):
    """
    ROS topic으로 공유된 /robot_i/next_move 후보들을 보고
    이번 cycle에서 실제로 실행할 robot을 결정한다.

    Conflict 기준:
        1. 같은 target_cube를 목표로 함
        2. 같은 current_zone에서 pick하려 함
        3. 같은 closer_zone에 place하려 함

    임시 할당 정책:
        conflict group 안에서 robot_id가 가장 낮은 robot이 winner.

    Winner:
        SUCCESS 반환 → Reach/Pick/Place 실행

    Loser:
        내 next_move와 local assignment를 지움
        blocked_by_robot을 기록
        RUNNING 반환 → winner가 끝날 때까지 대기
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Condition"
        self.robot_id = robot_id_from_agent(agent)
        self.neighbors = get_neighbor_robots(self.robot_id)

    async def run(self, agent, blackboard):
        ctx = ensure_swarm_context(agent, blackboard)

        my_cube = blackboard.get("target_cube")
        my_current = blackboard.get("cube_current_zone")
        my_closer = blackboard.get("closer_zone")

        if my_cube is None or my_current is None or my_closer is None:
            self.status = Status.FAILURE
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        my_current = int(my_current)
        my_closer = int(my_closer)

        # 내 후보를 /robot_i/next_move로 먼저 publish
        publish_next_move(agent, blackboard)

        # 모든 로봇이 /robot_i/next_move를 publish하고,
        # ROS callback이 서로의 후보를 받을 시간을 주기 위해 몇 tick 대기한다.
        announce_key = "allocation_announce_count"
        announce_count = int(blackboard.get(announce_key, 0))

        if announce_count < 2:
            blackboard[announce_key] = announce_count + 1

            print(
                f"[AllocationCheck] R{self.robot_id} announces "
                f"cube={my_cube}, current={my_current}, closer={my_closer}, "
                f"wait {announce_count + 1}/2"
            )

            self.status = Status.RUNNING
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        conflict_robot_ids = [self.robot_id]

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

            if same_cube or same_current_zone or same_closer_zone:
                conflict_robot_ids.append(int(neighbor_id))

        conflict_robot_ids = sorted(set(conflict_robot_ids))
        winner_id = min(conflict_robot_ids)

        if winner_id == self.robot_id:
            blackboard[announce_key] = 0

            if len(conflict_robot_ids) > 1:
                print(
                    f"[AllocationCheck] R{self.robot_id} wins allocation: "
                    f"cube={my_cube}, current={my_current}, closer={my_closer}, "
                    f"group={conflict_robot_ids}"
                )

            self.status = Status.SUCCESS
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        print(
            f"[AllocationCheck] R{self.robot_id} loses allocation: "
            f"winner=R{winner_id}, cube={my_cube}, "
            f"current={my_current}, closer={my_closer}, "
            f"group={conflict_robot_ids}"
        )

        clear_assignment(agent, blackboard)
        blackboard["blocked_by_robot"] = int(winner_id)
        blackboard["blocked_wait_ticks"] = 0

        self.status = Status.RUNNING
        blackboard[self.name] = {"status": self.status, "is_expanded": False}
        return self.status


# ---------------------------------------------------------------------
# Actions
# ---------------------------------------------------------------------
class FindContributableCube(Node):
    """
    기여 가능한 cube를 찾아 blackboard에 기록.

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
        # 이미 선택한 작업이 있으면 재선택하지 않고 유지한다.
        # AllocationCheck에서 후보 publish 후 비교하는 동안 target이 흔들리는 것을 막는다.
        if (
            "target_cube" in blackboard
            and "cube_current_zone" in blackboard
            and "closer_zone" in blackboard
        ):
            publish_next_move(agent, blackboard)

            print(
                f"[FindContributableCube] R{self.robot_id}: "
                f"keep existing assignment "
                f"{blackboard['target_cube']} "
                f"{blackboard['cube_current_zone']} -> {blackboard['closer_zone']}"
            )

            self.status = Status.SUCCESS
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        found = find_contributable_cube(agent, blackboard)

        if found is None:
            self.status = Status.FAILURE
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        cube_id, current_zone, closer_zone = found

        blackboard["target_cube"] = cube_id
        blackboard["cube_current_zone"] = int(current_zone)
        blackboard["closer_zone"] = int(closer_zone)

        publish_next_move(agent, blackboard)

        print(
            f"[FindContributableCube] R{self.robot_id}: "
            f"{cube_id} {current_zone} -> {closer_zone}"
        )

        self.status = Status.SUCCESS
        blackboard[self.name] = {"status": self.status, "is_expanded": False}
        return self.status


class ClearPlannedMove(Node):
    """
    Pick/Place/Home 복귀가 끝난 뒤
    내 next_move와 local assignment를 해제하는 노드.

    현재 XML에서는 사용하지 않아도 된다.
    XML에 <ClearPlannedMove/>를 넣을 경우를 대비해 Action 노드로 남겨둔다.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        clear_assignment(agent, blackboard)

        print(f"[ClearPlannedMove] R{self.robot_id}: cleared next_move")

        self.status = Status.SUCCESS
        blackboard[self.name] = {"status": self.status, "is_expanded": False}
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
            blackboard[self.name] = {"status": self.status, "is_expanded": False}
            return self.status

        print(f"[Reach:SEMANTIC] R{self.robot_id}: target zone {zone}")
        self.status = Status.SUCCESS
        blackboard[self.name] = {"status": self.status, "is_expanded": False}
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
                f"[Pick] R{self.robot_id}: missing cube_current_zone or {self.cube_key}"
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
        clear_assignment(agent, blackboard)
        return Status.FAILURE


class Place(ActionWithROSAction):
    """
    BTPlace action 호출.

    XML:
        <Place zone="{closer_zone}"/>

    실제 goal:
        BTPlace(robot_id, zone_id=closer_zone)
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
            return Status.SUCCESS
        
        msg = getattr(result, "message", "")
        print(f"[Place:FAIL] R{self.robot_id}: {cube} -> zone {zone}, msg={msg}")
        clear_assignment(agent, blackboard)
        return Status.FAILURE
    
class ReturnHome(Node):
    """
    Place 이후 home 복귀 완료 시점에 assignment를 해제하는 노드.

    현재 구조에서는 BTPlace low-level sequence가 place 이후 home 복귀까지 수행한다고 가정한다.
    따라서 ReturnHome은 실제 ROS action을 추가로 보내지 않고,
    Place가 SUCCESS 된 다음 tick에서 next_move와 local assignment를 clear한다.

    나중에 /bt/home 또는 /bt/reach_home action이 생기면
    이 노드를 ActionWithROSAction 기반으로 바꾸면 된다.
    """

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = "Action"
        self.robot_id = robot_id_from_agent(agent)

    async def run(self, agent, blackboard):
        print(f"[ReturnHome] R{self.robot_id}: home completed, clearing assignment")

        clear_assignment(agent, blackboard)

        self.status = Status.SUCCESS
        blackboard[self.name] = {"status": self.status, "is_expanded": False}
        return self.status