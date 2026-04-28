"""
safety_check.py
로봇 i가 이번 tick에 이동하려는 closer_zone이
인근 로봇과 충돌하는지 판단하는 py_trees Condition 노드.

PlannedMovesCache를 주입받아 /robot_{i}/planned_move 토픽 데이터를 읽음.
"""

import py_trees
from state_cache import PlannedMovesCache


def get_neighbor_robots(robot_id: int, grid_size: int = 4) -> list[int]:
    d = grid_size - 1
    ri = (robot_id - 1) // d
    ci = (robot_id - 1) % d
    neighbors = []
    for dr in [-1, 0, 1]:
        for dc in [-1, 0, 1]:
            if dr == 0 and dc == 0:
                continue
            nr, nc = ri + dr, ci + dc
            if 0 <= nr < d and 0 <= nc < d:
                neighbors.append(nr * d + nc + 1)
    return neighbors


class SafetyCheck(py_trees.behaviour.Behaviour):
    """
    FindContributableCube가 결정한 closer_zone을
    인근 로봇의 PlannedMovesCache와 비교.

    충돌 시 낮은 robot_id 우선, 높은 쪽 FAILURE.
    """

    def __init__(self, robot_id: int, planned_moves_cache: PlannedMovesCache, grid_size: int = 4):
        super().__init__(name=f"SafetyCheck(R{robot_id})")
        self.robot_id = robot_id
        self.neighbors = get_neighbor_robots(robot_id, grid_size)
        self.planned_moves_cache = planned_moves_cache

        self.blackboard = self.attach_blackboard_client(name=f"R{robot_id}_safety")
        self.blackboard.register_key("closer_zone", access=py_trees.common.Access.READ)

    def update(self) -> py_trees.common.Status:
        try:
            my_zone = self.blackboard.closer_zone
        except KeyError:
            self.feedback_message = "closer_zone not set"
            return py_trees.common.Status.FAILURE

        for neighbor_id in self.neighbors:
            neighbor_zone = self.planned_moves_cache.get(neighbor_id)
            if neighbor_zone is None:
                continue
            if neighbor_zone == my_zone:
                if self.robot_id > neighbor_id:
                    self.planned_moves_cache.remove(self.robot_id)
                    self.feedback_message = (
                        f"collision with R{neighbor_id} at zone {my_zone} → yield"
                    )
                    return py_trees.common.Status.FAILURE
                else:
                    self.feedback_message = (
                        f"collision with R{neighbor_id} at zone {my_zone} → proceed"
                    )

        self.feedback_message = f"zone {my_zone} clear"
        return py_trees.common.Status.SUCCESS


def make_safety_check(
    robot_id: int,
    planned_moves_cache: PlannedMovesCache,
    grid_size: int = 4,
) -> SafetyCheck:
    return SafetyCheck(robot_id, planned_moves_cache, grid_size)