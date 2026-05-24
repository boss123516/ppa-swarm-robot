import json

from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from modules.base_bt_nodes import (
    BTNodeList,
    Status,
    Node,
    Sequence,
    Fallback,
    ReactiveSequence,
    ReactiveFallback,
    Parallel,
)
from modules.base_bt_nodes_ros import ActionWithROSAction, ConditionWithROSTopics

try:
    from robot_grid_interfaces.action import Reach as ReachAction, Pick as PickAction, Place as PlaceAction
except Exception:
    ReachAction = None
    PickAction = None
    PlaceAction = None

CUSTOM_ACTION_NODES = ["Reach", "Pick", "Place"]
CUSTOM_CONDITION_NODES = ["ItemAt", "IsHolding", "IsRobotAt", "IsCollisionFree", "AllGoalsSatisfied", "IsGoalSatisfied"]

NODE_DESCRIPTIONS = {
    # Actions — behavioral semantics + interface only
    "Reach": "Robot's arm moves to a target grid cell. Params: robot_id, cell_id.",
    "Pick": "Robot grasps whatever item lies at its current cell. Params: robot_id.",
    "Place": "Robot releases its held item onto its current cell. Params: robot_id.",
    # Conditions — meaning + interface only
    "ItemAt": "True when the named item is in the named cell. Params: item_id, cell_id.",
    "IsHolding": "True when the named robot is currently grasping the named item. Params: robot_id, item_id.",
    "IsRobotAt": "True when the named robot's arm is at the named cell. Params: robot_id, cell_id.",
    "IsCollisionFree": "True when the named robot can safely enter the named cell without conflict. Params: robot_id, cell_id.",
    "IsGoalSatisfied": "True when the named item has reached its goal cell. Params: item_id.",
    "AllGoalsSatisfied": "True when every goal in the task is satisfied. Params: none.",
}

BTNodeList.ACTION_NODES.extend([n for n in CUSTOM_ACTION_NODES if n not in BTNodeList.ACTION_NODES])
BTNodeList.CONDITION_NODES.extend([n for n in CUSTOM_CONDITION_NODES if n not in BTNodeList.CONDITION_NODES])


def get_action_effects(action_name, params):
    """Action 이름 + 파라미터 → effects dict. 미등록 액션은 빈 eff."""
    eff_fn = ACTION_EFFECTS.get(action_name)
    if eff_fn is None:
        return {'makes_true': [], 'makes_false': []}
    return eff_fn(params)

STATE_TOPIC = "/state_publisher"


class _GridStateCondition(ConditionWithROSTopics):
    def __init__(self, name, agent):
        super().__init__(name, agent, [(String, STATE_TOPIC, "grid_state")])

    def _load_state(self, blackboard):
        # Agent가 갱신하는 blackboard 우선 사용 (subscription 중복 문제 방지)
        state = blackboard.get("grid_state")
        if state is not None:
            return state
        # fallback: 자체 cache
        msg = self._cache.get("grid_state")
        if msg is None:
            return None
        try:
            state = json.loads(msg.data)
        except Exception:
            return None
        blackboard["grid_state"] = state
        return state
        

class ItemAt(_GridStateCondition):
    def __init__(self, name, agent, item_id="purple_box", cell_id="0,0"):
        super().__init__(name, agent)
        self.item_id = str(item_id)
        self.cell_id = str(cell_id)

    def _predicate(self, agent, blackboard):
        state = self._load_state(blackboard)
        if state is None:
            return False
        item = state.get("boxes", {}).get(self.item_id)
        if item is None:
            return False
        return item.get("cell") == self.cell_id and item.get("held_by") is None


class IsHolding(_GridStateCondition):
    def __init__(self, name, agent, robot_id="R0", item_id=None):
        super().__init__(name, agent)
        self.robot_id = str(robot_id)
        self.item_id = None if item_id in (None, "None") else str(item_id)

    def _predicate(self, agent, blackboard):
        state = self._load_state(blackboard)
        if state is None:
            return False
        holding = state.get("robot_holding", {}).get(self.robot_id, "empty")
        if self.item_id is None:
            return holding != "empty"
        return holding == self.item_id

class AllGoalsSatisfied(_GridStateCondition):
    def __init__(self, name, agent):
        super().__init__(name, agent)

    def _predicate(self, agent, blackboard):
        state = self._load_state(blackboard)
        if state is None:
            return False
        return bool(state.get("all_goals_satisfied", False))


class IsGoalSatisfied(_GridStateCondition):
    def __init__(self, name, agent, item_id="purple_box"):
        super().__init__(name, agent)
        self.item_id = str(item_id)

    def _predicate(self, agent, blackboard):
        state = self._load_state(blackboard)
        if state is None:
            return False
        item = state.get("boxes", {}).get(self.item_id)
        if item is None:
            return False
        return item.get("cell") == item.get("goal_cell") and item.get("held_by") is None


class IsRobotAt(_GridStateCondition):
    def __init__(self, name, agent, robot_id="R0", cell_id="0,0"):
        super().__init__(name, agent)
        self.robot_id = str(robot_id)
        self.cell_id = str(cell_id)

    def _predicate(self, agent, blackboard):
        state = self._load_state(blackboard)
        if state is None:
            return False
        robot_at = state.get("robot_at", {})
        reached = robot_at.get(self.robot_id) == self.cell_id
        blackboard.setdefault("reach_targets", set()).add((self.robot_id, self.cell_id))
        return reached


class IsCollisionFree(_GridStateCondition):
    """같은 셀을 타겟으로 하는 다른 로봇이 있으면 FAILURE.
    충돌 시 LLM이 Wait"""
    def __init__(self, name, agent, robot_id="R0", cell_id="0,0"):
        super().__init__(name, agent)
        self.robot_id = str(robot_id)
        self.cell_id = str(cell_id)

    def _predicate(self, agent, blackboard):
        # 1) 로봇 충돌
        reach_targets = blackboard.get("reach_targets", set())
        for rid, cell in reach_targets:
            if rid != self.robot_id and cell == self.cell_id:
                return False
        # 2) 리소스 충돌: 들고 있으면 Place용 → 셀에 아이템 있으면 FAIL
        state = self._load_state(blackboard)
        if state:
            holding = state.get("robot_holding", {}).get(self.robot_id, "empty")
            if holding != "empty":
                for item_id, info in state.get("boxes", {}).items():
                    if info.get("cell") == self.cell_id and info.get("held_by") is None:
                        return False
        return True


class _GridActionBase(ActionWithROSAction):
    def _result_ok(self, result, status_code=None):
        status_ok = True if status_code is None else status_code == GoalStatus.STATUS_SUCCEEDED
        payload_ok = bool(getattr(result, "success", False))
        return status_ok and payload_ok

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        return Status.SUCCESS if self._result_ok(result, status_code) else Status.FAILURE


class Reach(_GridActionBase):
    def __init__(self, name, agent, robot_id="R0", cell_id="0,0"):
        if ReachAction is None:
            raise RuntimeError("robot_grid_interfaces is not available. Build ros2_ws/src/robot_grid_interfaces first.")
        super().__init__(name, agent, (ReachAction, "/reach"))
        self.robot_id = str(robot_id)
        self.cell_id = str(cell_id)

    def _build_goal(self, agent, blackboard):
        goal = ReachAction.Goal()
        goal.robot_id = self.robot_id
        goal.cell_id = self.cell_id
        return goal

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        # Reach 완료 → reach_targets에서 제거
        reach_targets = blackboard.get("reach_targets")
        if reach_targets is not None:
            reach_targets.discard((self.robot_id, self.cell_id))
        return Status.SUCCESS if self._result_ok(result, status_code) else Status.FAILURE


class Pick(_GridActionBase):
    def __init__(self, name, agent, robot_id="R0"):
        if PickAction is None:
            raise RuntimeError("robot_grid_interfaces is not available. Build ros2_ws/src/robot_grid_interfaces first.")
        super().__init__(name, agent, (PickAction, "/pick"))
        self.robot_id = str(robot_id)

    def _build_goal(self, agent, blackboard):
        goal = PickAction.Goal()
        goal.robot_id = self.robot_id
        # pickup 셀 기록: 현재 로봇 위치 = pickup 위치
        state = blackboard.get("grid_state")
        if state:
            pickup_cell = state.get("robot_at", {}).get(self.robot_id)
            if pickup_cell:
                blackboard.setdefault("pickup_cells", {})[self.robot_id] = pickup_cell
        return goal


class Place(_GridActionBase):
    def __init__(self, name, agent, robot_id="R0"):
        if PlaceAction is None:
            raise RuntimeError("robot_grid_interfaces is not available. Build ros2_ws/src/robot_grid_interfaces first.")
        super().__init__(name, agent, (PlaceAction, "/place"))
        self.robot_id = str(robot_id)

    def _build_goal(self, agent, blackboard):
        goal = PlaceAction.Goal()
        goal.robot_id = self.robot_id
        return goal


