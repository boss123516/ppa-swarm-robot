"""
bt_nodes.py
ProblemSolvingBT 실행에 필요한 py_trees 액션 노드 모음.

ROS2 Action Client 활성화 버전.

중요 설계:
- Reach 노드는 실제 ROS action을 보내지 않는 semantic node로 사용한다.
- 실제 로봇 이동은 Pick / Place action 내부의 low-level sequence가 담당한다.
- Pick / Place는 ROS2 action 완료까지 RUNNING 반환 후 SUCCESS/FAILURE 처리한다.
- CubeStateCache, PlannedMovesCache를 주입받아 사용한다.
- 전역 dict(MOCK_CUBE_STATE, PLANNED_MOVES) 참조 없음.
"""

from __future__ import annotations

import py_trees

from state_cache import CubeStateCache, PlannedMovesCache
from contribution_check import get_reachable_zones, manhattan_distance
from omx_sim_interfaces.action import BTPick, BTPlace


# -----------------------------------------------------------------------
# FindContributableCube
# -----------------------------------------------------------------------
class FindContributableCube(py_trees.behaviour.Behaviour):
    """
    내 reachable_zones 안에서 기여 가능한 cube를 찾아
    Blackboard에 기록하는 노드.

    Blackboard에 쓰는 값:
        target_cube       : 선택된 cube id
        cube_current_zone : cube의 현재 zone
        closer_zone       : goal에 더 가까운 다음 zone

    PlannedMovesCache에도 closer_zone을 기록한다.
    SafetyCheck가 이웃 로봇과 충돌 체크할 때 사용한다.
    """

    def __init__(
        self,
        robot_id: int,
        cube_cache: CubeStateCache,
        planned_moves_cache: PlannedMovesCache,
    ):
        super().__init__(name=f"FindContributableCube(R{robot_id})")

        self.robot_id = robot_id
        self.reachable_zones = get_reachable_zones(robot_id)
        self.cube_cache = cube_cache
        self.planned_moves_cache = planned_moves_cache

        self.blackboard = self.attach_blackboard_client(name=f"R{robot_id}")

        self.blackboard.register_key(
            "target_cube",
            access=py_trees.common.Access.WRITE,
        )
        self.blackboard.register_key(
            "cube_current_zone",
            access=py_trees.common.Access.WRITE,
        )
        self.blackboard.register_key(
            "closer_zone",
            access=py_trees.common.Access.WRITE,
        )

    def update(self) -> py_trees.common.Status:
        for cube_id, state in self.cube_cache.get_all().items():
            current = int(state["current"])
            goal = int(state["goal"])

            if current not in self.reachable_zones:
                continue

            if current == goal:
                continue

            current_dist = manhattan_distance(current, goal)

            closer_zone = None
            for zone in self.reachable_zones:
                if manhattan_distance(zone, goal) < current_dist:
                    closer_zone = zone
                    break

            if closer_zone is None:
                continue

            self.blackboard.target_cube = cube_id
            self.blackboard.cube_current_zone = current
            self.blackboard.closer_zone = closer_zone

            self.planned_moves_cache.set(self.robot_id, closer_zone)

            self.feedback_message = (
                f"{cube_id}: zone {current} → {closer_zone} (goal: {goal})"
            )

            return py_trees.common.Status.SUCCESS

        self.feedback_message = "no contributable cube found"
        return py_trees.common.Status.FAILURE


# -----------------------------------------------------------------------
# Reach
# -----------------------------------------------------------------------
class Reach(py_trees.behaviour.Behaviour):
    """
    Semantic Reach node.

    이 노드는 실제 ROS action을 보내지 않는다.

    이유:
        bt_motion_planner.get_pick_sequence() 안에 이미
            reach → reach → reach → pick → lift → home
        전체 동작이 포함되어 있다.

        bt_motion_planner.get_place_sequence() 안에도 이미
            reach → reach → place → lift → home
        전체 동작이 포함되어 있다.

    따라서 IdenticalBT 안의 Reach는
        "다음 Pick/Place가 사용할 zone을 Blackboard에서 확인하는 단계"
    로만 사용하고 바로 SUCCESS를 반환한다.
    """

    def __init__(self, robot_id: int, target: str = "cube_current_zone"):
        super().__init__(name=f"Reach(R{robot_id})")

        self.robot_id = robot_id
        self.target = target

        self.blackboard = self.attach_blackboard_client(
            name=f"R{robot_id}_reach_{target}"
        )
        self.blackboard.register_key(
            target,
            access=py_trees.common.Access.READ,
        )

        # bt_runner.py가 _reach_client를 주입해도 사용하지 않는다.
        # 호환성 유지용으로만 둔다.
        self._reach_client = None

    def update(self) -> py_trees.common.Status:
        zone = int(getattr(self.blackboard, self.target))

        self.feedback_message = f"semantic reach target zone={zone}"
        print(f"    [Reach:SEMANTIC] R{self.robot_id} target zone {zone}")

        return py_trees.common.Status.SUCCESS


# -----------------------------------------------------------------------
# Pick
# -----------------------------------------------------------------------
class Pick(py_trees.behaviour.Behaviour):
    """
    Blackboard의 target_cube를 집는 노드.

    실제 동작:
        BTPick(robot_id, zone_id=cube_current_zone) 전송

    BTPick은 bt_action_server.py에서 get_pick_sequence()로 변환되고,
    그 내부에서 실제 reach / pick / lift / home 동작이 수행된다.
    """

    def __init__(self, robot_id: int):
        super().__init__(name=f"Pick(R{robot_id})")

        self.robot_id = robot_id

        self.blackboard = self.attach_blackboard_client(name=f"R{robot_id}_pick")
        self.blackboard.register_key(
            "target_cube",
            access=py_trees.common.Access.READ,
        )
        self.blackboard.register_key(
            "cube_current_zone",
            access=py_trees.common.Access.READ,
        )

        self._pick_client = None

        self._goal_sent = False
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None

    def initialise(self):
        self._goal_sent = False
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None

    def update(self) -> py_trees.common.Status:
        cube = self.blackboard.target_cube
        zone = int(self.blackboard.cube_current_zone)

        if self._pick_client is None:
            print(f"    [Pick:MOCK] R{self.robot_id} picks {cube} at zone {zone}")
            return py_trees.common.Status.SUCCESS

        if not self._pick_client.wait_for_server(timeout_sec=0.1):
            self.feedback_message = "BTPick server not available"
            return py_trees.common.Status.RUNNING

        # 1) 아직 goal 안 보냈으면 보냄
        if not self._goal_sent:
            print(f"    [Pick] R{self.robot_id} picks {cube} at zone {zone}")

            goal = BTPick.Goal()
            goal.robot_id = int(self.robot_id)
            goal.zone_id = int(zone)

            self._goal_future = self._pick_client.send_goal_async(goal)
            self._goal_sent = True

            self.feedback_message = f"sent pick goal: zone {zone}"
            return py_trees.common.Status.RUNNING

        # 2) goal accepted 대기
        if self._goal_handle is None:
            if self._goal_future is None:
                self.feedback_message = "pick goal future missing"
                return py_trees.common.Status.FAILURE

            if not self._goal_future.done():
                return py_trees.common.Status.RUNNING

            self._goal_handle = self._goal_future.result()

            if self._goal_handle is None:
                self.feedback_message = "pick goal handle none"
                return py_trees.common.Status.FAILURE

            if not self._goal_handle.accepted:
                self.feedback_message = "pick goal rejected"
                return py_trees.common.Status.FAILURE

            self._result_future = self._goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        # 3) result 대기
        if self._result_future is None:
            return py_trees.common.Status.RUNNING

        if not self._result_future.done():
            return py_trees.common.Status.RUNNING

        result_wrapper = self._result_future.result()

        if result_wrapper is None:
            self.feedback_message = "pick result none"
            return py_trees.common.Status.FAILURE

        result = result_wrapper.result

        if result.success:
            self.feedback_message = f"pick success: {cube} at zone {zone}"
            print(f"    [Pick:SUCCESS] R{self.robot_id} picked {cube} at zone {zone}")
            return py_trees.common.Status.SUCCESS

        self.feedback_message = f"pick failed: {result.message}"
        print(
            f"    [Pick:FAIL] R{self.robot_id} {cube} "
            f"at zone {zone}: {result.message}"
        )
        return py_trees.common.Status.FAILURE


# -----------------------------------------------------------------------
# Place
# -----------------------------------------------------------------------
class Place(py_trees.behaviour.Behaviour):
    """
    Blackboard의 closer_zone에 cube를 내려놓는 노드.

    실제 동작:
        BTPlace(robot_id, zone_id=closer_zone) 전송

    BTPlace는 bt_action_server.py에서 get_place_sequence()로 변환되고,
    그 내부에서 실제 reach / place / lift / home 동작이 수행된다.
    """

    def __init__(self, robot_id: int):
        super().__init__(name=f"Place(R{robot_id})")

        self.robot_id = robot_id

        self.blackboard = self.attach_blackboard_client(name=f"R{robot_id}_place")
        self.blackboard.register_key(
            "target_cube",
            access=py_trees.common.Access.READ,
        )
        self.blackboard.register_key(
            "closer_zone",
            access=py_trees.common.Access.READ,
        )

        self._place_client = None

        self._goal_sent = False
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None

    def initialise(self):
        self._goal_sent = False
        self._goal_future = None
        self._goal_handle = None
        self._result_future = None

    def update(self) -> py_trees.common.Status:
        cube = self.blackboard.target_cube
        zone = int(self.blackboard.closer_zone)

        if self._place_client is None:
            print(f"    [Place:MOCK] R{self.robot_id} places {cube} → zone {zone}")
            return py_trees.common.Status.SUCCESS

        if not self._place_client.wait_for_server(timeout_sec=0.1):
            self.feedback_message = "BTPlace server not available"
            return py_trees.common.Status.RUNNING

        # 1) 아직 goal 안 보냈으면 보냄
        if not self._goal_sent:
            print(f"    [Place] R{self.robot_id} places {cube} → zone {zone}")

            goal = BTPlace.Goal()
            goal.robot_id = int(self.robot_id)
            goal.zone_id = int(zone)

            self._goal_future = self._place_client.send_goal_async(goal)
            self._goal_sent = True

            self.feedback_message = f"sent place goal: zone {zone}"
            return py_trees.common.Status.RUNNING

        # 2) goal accepted 대기
        if self._goal_handle is None:
            if self._goal_future is None:
                self.feedback_message = "place goal future missing"
                return py_trees.common.Status.FAILURE

            if not self._goal_future.done():
                return py_trees.common.Status.RUNNING

            self._goal_handle = self._goal_future.result()

            if self._goal_handle is None:
                self.feedback_message = "place goal handle none"
                return py_trees.common.Status.FAILURE

            if not self._goal_handle.accepted:
                self.feedback_message = "place goal rejected"
                return py_trees.common.Status.FAILURE

            self._result_future = self._goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        # 3) result 대기
        if self._result_future is None:
            return py_trees.common.Status.RUNNING

        if not self._result_future.done():
            return py_trees.common.Status.RUNNING

        result_wrapper = self._result_future.result()

        if result_wrapper is None:
            self.feedback_message = "place result none"
            return py_trees.common.Status.FAILURE

        result = result_wrapper.result

        if result.success:
            self.feedback_message = f"place success: {cube} → zone {zone}"
            print(f"    [Place:SUCCESS] R{self.robot_id} placed {cube} → zone {zone}")
            return py_trees.common.Status.SUCCESS

        self.feedback_message = f"place failed: {result.message}"
        print(
            f"    [Place:FAIL] R{self.robot_id} {cube} "
            f"→ zone {zone}: {result.message}"
        )
        return py_trees.common.Status.FAILURE