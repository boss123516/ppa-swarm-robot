"""
contribution_check.py
로봇 i가 현재 상황에서 기여 가능한지 판단하는 py_trees Condition 노드 3개.

노드 구성:
    IsAnyCubeInMyReachableZones  - 내 zone 안에 cube가 있는가?
    HasCubeNotAtGoal             - 그 cube가 아직 goal에 안 갔는가?
    CanMoveTowardGoal            - 내가 goal 방향으로 옮길 수 있는가?

세 노드를 Sequence로 묶으면 ContributionCheck가 됨.

CubeStateCache를 주입받아 /sim_state 토픽 데이터를 읽음.
"""

import py_trees
from state_cache import CubeStateCache


# -----------------------------------------------------------------------
# 유틸 함수
# -----------------------------------------------------------------------
def get_reachable_zones(robot_id: int) -> list[int]:
    idx = robot_id - 1
    row = idx // 3
    col = idx % 3
    base_i = (row * 4) + col + 1
    return [base_i, base_i + 1, base_i + 4, base_i + 5]


def zone_to_xy(zone: int) -> tuple[int, int]:
    row = (zone - 1) // 4
    col = (zone - 1) % 4
    return row, col


def manhattan_distance(zone_a: int, zone_b: int) -> int:
    ax, ay = zone_to_xy(zone_a)
    bx, by = zone_to_xy(zone_b)
    return abs(ax - bx) + abs(ay - by)


# -----------------------------------------------------------------------
# Condition 노드 1: IsAnyCubeInMyReachableZones
# -----------------------------------------------------------------------
class IsAnyCubeInMyReachableZones(py_trees.behaviour.Behaviour):
    def __init__(self, robot_id: int, cube_cache: CubeStateCache):
        super().__init__(name=f"IsAnyCubeInMyZones(R{robot_id})")
        self.robot_id = robot_id
        self.reachable_zones = get_reachable_zones(robot_id)
        self.cube_cache = cube_cache

    def update(self) -> py_trees.common.Status:
        for cube_id, state in self.cube_cache.get_all().items():
            if state["current"] in self.reachable_zones:
                self.feedback_message = f"{cube_id} at zone {state['current']}"
                return py_trees.common.Status.SUCCESS
        self.feedback_message = "no cube in range"
        return py_trees.common.Status.FAILURE


# -----------------------------------------------------------------------
# Condition 노드 2: HasCubeNotAtGoal
# -----------------------------------------------------------------------
class HasCubeNotAtGoal(py_trees.behaviour.Behaviour):
    def __init__(self, robot_id: int, cube_cache: CubeStateCache):
        super().__init__(name=f"HasCubeNotAtGoal(R{robot_id})")
        self.robot_id = robot_id
        self.reachable_zones = get_reachable_zones(robot_id)
        self.cube_cache = cube_cache

    def update(self) -> py_trees.common.Status:
        for cube_id, state in self.cube_cache.get_all().items():
            if state["current"] in self.reachable_zones:
                if state["current"] != state["goal"]:
                    self.feedback_message = f"{cube_id} not at goal"
                    return py_trees.common.Status.SUCCESS
        self.feedback_message = "all cubes at goal"
        return py_trees.common.Status.FAILURE


# -----------------------------------------------------------------------
# Condition 노드 3: CanMoveTowardGoal
# -----------------------------------------------------------------------
class CanMoveTowardGoal(py_trees.behaviour.Behaviour):
    def __init__(self, robot_id: int, cube_cache: CubeStateCache):
        super().__init__(name=f"CanMoveTowardGoal(R{robot_id})")
        self.robot_id = robot_id
        self.reachable_zones = get_reachable_zones(robot_id)
        self.cube_cache = cube_cache

    def update(self) -> py_trees.common.Status:
        for cube_id, state in self.cube_cache.get_all().items():
            current = state["current"]
            goal = state["goal"]
            if current not in self.reachable_zones:
                continue
            if current == goal:
                continue
            current_dist = manhattan_distance(current, goal)
            for zone in self.reachable_zones:
                if manhattan_distance(zone, goal) < current_dist:
                    self.feedback_message = f"{cube_id} can move {current} → {zone}"
                    return py_trees.common.Status.SUCCESS
        self.feedback_message = "cannot move any cube toward goal"
        return py_trees.common.Status.FAILURE


# -----------------------------------------------------------------------
# ContributionCheck 서브트리
# -----------------------------------------------------------------------
def make_contribution_check(
    robot_id: int,
    cube_cache: CubeStateCache,
) -> py_trees.composites.Sequence:
    sequence = py_trees.composites.Sequence(
        name=f"ContributionCheck(R{robot_id})",
        memory=False,
    )
    sequence.add_children([
        IsAnyCubeInMyReachableZones(robot_id, cube_cache),
        HasCubeNotAtGoal(robot_id, cube_cache),
        CanMoveTowardGoal(robot_id, cube_cache),
    ])
    return sequence