"""
swarm_bt_runner.py
==================

[ALTERNATIVE RUNNER] free-swarm-robot-bt용 standalone centralized swarm runner.

이 파일은 아래 명령으로 직접 실행할 때만 사용된다.

    cd ~/swarm-robot-bt/free-swarm-robot-bt
    python3 swarm_bt_runner.py

역할:
    - py_bt_ros/main_swarm.py와는 별개로 동작하는 독립 runner이다.
    - config_swarm_robot.yaml을 읽지 않는다.
    - py_bt_ros의 Agent.create_behavior_tree()를 사용하지 않는다.
    - 기본적으로 아래 XML을 읽는다.

        ~/swarm-robot-bt/py_bt_ros/scenarios/swarm_robot/default_bt.xml

    - 단, XML BT를 실제 py_bt_ros BT 객체로 tick하는 것은 아니다.
    - XML에서 SelectContributableCube, AllocationCheck, Reach, Pick, Place
      같은 node sequence를 추출하여 source of truth처럼 참고한다.
    - 실제 Select / Allocation / Execution은 Python 내부 로직으로 수행하고,
      실행 단계에서 /bt/pick, /bt/place ROS action을 호출한다.

현재 프로젝트에서의 의미:
    - py_bt_ros의 process tick 지연 문제를 피하기 위한 별도 실험용 runner이다.
    - XML-guided centralized runner에 가깝다.
    - "실제 py_bt_ros BT node를 tick한다"기보다는
      "XML 순서를 참고해서 중앙집중식으로 실행한다"라고 보는 것이 정확하다.

주의:
    - py_bt_ros/modules/swarm_bt_runner.py와 이름이 비슷하지만 다른 파일이다.
    - main_swarm.py --config ... 명령으로 실행할 때는 이 파일이 사용되지 않는다.
    - 현재 5x5 테스트의 주 실행 경로가 py_bt_ros/main_swarm.py라면
      이 파일은 당장 수정 대상이 아니다.
"""


"""
swarm_bt_runner.py
==================

Centralized synchronized runner for swarm_robot default_bt.xml.

핵심:
    - py_bt_ros를 robot_1~robot_9로 9개 띄우지 않는다.
    - 대신 하나의 runner가 default_bt.xml을 읽는다.
    - default_bt.xml의 BT node 순서를 source of truth로 사용한다.
    - 하나의 decision cycle 안에서 R1~R9 후보를 전부 계산한다.
    - allocation을 한 번에 결정한다.
    - selected robot들에게 /bt/pick, /bt/place action을 보낸다.

읽는 BT XML:
    기본값:
        ~/swarm-robot-bt/py_bt_ros/scenarios/swarm_robot/default_bt.xml

    변경 가능:
        SWARM_BT_XML=/path/to/default_bt.xml python3 swarm_bt_runner.py

필요 실행 노드:
    Terminal 1:
        ros2 run omx_sim sim_action_server

    Terminal 2:
        ros2 run omx_sim bt_action_server

    Terminal 3:
        python3 swarm_pipeline.py
        또는 /task_spec 수동 publish

    Terminal 4:
        python3 swarm_bt_runner.py
"""

from __future__ import annotations

import json
import os
import threading
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from typing import Any, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from omx_sim_interfaces.action import BTPick, BTPlace


# ---------------------------------------------------------------------
# BT XML configuration
# ---------------------------------------------------------------------
DEFAULT_BT_XML_PATH = os.path.expanduser(
    os.getenv(
        "SWARM_BT_XML",
        "~/swarm-robot-bt/py_bt_ros/scenarios/swarm_robot/default_bt.xml",
    )
)


# ---------------------------------------------------------------------
# Grid configuration
# ---------------------------------------------------------------------
def _read_grid_size() -> int:
    raw = os.getenv("OMX_GRID_SIZE") or os.getenv("GRID_SIZE") or "5"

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
# Timing policy
# ---------------------------------------------------------------------
CYCLE_PERIOD_SEC = 0.5
ACTION_TIMEOUT_SEC = 40.0
POST_EXECUTION_SETTLE_SEC = 1.0


# ---------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------
@dataclass
class Candidate:
    robot_id: int
    cube_id: str
    current_zone: int
    closer_zone: int
    goal_zone: int


@dataclass
class ExecutionResult:
    robot_id: int
    cube_id: str
    current_zone: int
    closer_zone: int
    pick_ok: bool
    place_ok: bool
    message: str


# ---------------------------------------------------------------------
# BT XML loading
# ---------------------------------------------------------------------
def _strip_namespace(tag: str) -> str:
    if "}" in tag:
        return tag.split("}", 1)[1]
    return tag


def normalize_xml_var(value: Any) -> str:
    return str(value).replace("{", "").replace("}", "").strip()


def load_bt_program(xml_path: str = DEFAULT_BT_XML_PATH) -> list[dict[str, Any]]:
    """
    py_bt_ros/scenarios/swarm_robot/default_bt.xml을 읽어서
    실행할 BT node sequence를 추출한다.

    지원 구조 예:
        <root BTCPP_format="4">
          <BehaviorTree ID="swarm_robot_identical_bt">
            <ReactiveSequence>
              <SelectContributableCube/>
              <AllocationCheck/>
              <Reach zone="{cube_current_zone}"/>
              <Pick cube="{target_cube}"/>
              <Reach zone="{closer_zone}"/>
              <Place zone="{closer_zone}"/>
            </ReactiveSequence>
          </BehaviorTree>
        </root>

    반환 예:
        [
          {"tag": "SelectContributableCube", "attrs": {}},
          {"tag": "AllocationCheck", "attrs": {}},
          {"tag": "Reach", "attrs": {"zone": "{cube_current_zone}"}},
          {"tag": "Pick", "attrs": {"cube": "{target_cube}"}},
          {"tag": "Reach", "attrs": {"zone": "{closer_zone}"}},
          {"tag": "Place", "attrs": {"zone": "{closer_zone}"}},
        ]
    """
    xml_path = os.path.expanduser(xml_path)

    if not os.path.exists(xml_path):
        raise FileNotFoundError(f"BT XML not found: {xml_path}")

    tree = ET.parse(xml_path)
    root = tree.getroot()

    root_tag = _strip_namespace(root.tag)

    if root_tag != "root":
        raise ValueError(f"Expected <root>, got <{root_tag}> in {xml_path}")

    behavior_tree = None

    for child in root:
        if _strip_namespace(child.tag) == "BehaviorTree":
            behavior_tree = child
            break

    if behavior_tree is None:
        raise ValueError(f"<BehaviorTree> not found in {xml_path}")

    children = list(behavior_tree)

    if not children:
        raise ValueError(f"<BehaviorTree> has no child node in {xml_path}")

    bt_body = children[0]

    program: list[dict[str, Any]] = []

    def walk(elem):
        tag = _strip_namespace(elem.tag)

        # Control node는 중앙 runner에서 구조만 확인하고 child만 flatten한다.
        if tag in {
            "Sequence",
            "ReactiveSequence",
            "Fallback",
            "ReactiveFallback",
            "Selector",
        }:
            for child in elem:
                walk(child)
            return

        program.append(
            {
                "tag": tag,
                "attrs": dict(elem.attrib),
            }
        )

    walk(bt_body)

    tags = [node["tag"] for node in program]

    required = [
        "SelectContributableCube",
        "AllocationCheck",
        "Pick",
        "Place",
    ]

    for req in required:
        if req not in tags:
            raise ValueError(
                f"default_bt.xml must include <{req}/> node. "
                f"Loaded tags={tags}"
            )

    select_idx = tags.index("SelectContributableCube")
    alloc_idx = tags.index("AllocationCheck")
    pick_idx = tags.index("Pick")
    place_idx = tags.index("Place")

    if not (select_idx < alloc_idx < pick_idx < place_idx):
        raise ValueError(
            "Unsupported BT order. Expected: "
            "SelectContributableCube -> AllocationCheck -> Pick -> Place. "
            f"Loaded tags={tags}"
        )

    return program


# ---------------------------------------------------------------------
# Grid utility
# ---------------------------------------------------------------------
def get_reachable_zones(robot_id: int, grid_size: int = GRID_SIZE) -> list[int]:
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


def cube_id_to_obj_name(cube_id: str) -> Optional[str]:
    """
    C1 -> obj_task1
    C2 -> obj_task2
    """
    if not cube_id.startswith("C"):
        return None

    suffix = cube_id[1:]

    if not suffix.isdigit():
        return None

    return f"obj_task{int(suffix)}"


# ---------------------------------------------------------------------
# Main runner node
# ---------------------------------------------------------------------
class SwarmBTRunner(Node):
    def __init__(self):
        super().__init__("swarm_bt_runner")

        self.callback_group = ReentrantCallbackGroup()

        self._state_lock = threading.RLock()
        self._latest_state: Optional[dict[str, Any]] = None
        self._active_robots: set[int] = set()

        # default_bt.xml load
        self._bt_xml_path = DEFAULT_BT_XML_PATH
        self._bt_program = load_bt_program(self._bt_xml_path)

        self.create_subscription(
            String,
            "/sim_state",
            self._on_sim_state,
            10,
            callback_group=self.callback_group,
        )

        self._pick_client = ActionClient(
            self,
            BTPick,
            "/bt/pick",
            callback_group=self.callback_group,
        )

        self._place_client = ActionClient(
            self,
            BTPlace,
            "/bt/place",
            callback_group=self.callback_group,
        )

        self.get_logger().info(
            f"SwarmBTRunner started. GRID_SIZE={GRID_SIZE}, "
            f"TOTAL_ROBOTS={TOTAL_ROBOTS}"
        )

        self.get_logger().info(f"Loaded BT XML: {self._bt_xml_path}")
        self.get_logger().info(
            "BT program: "
            + " -> ".join(node["tag"] for node in self._bt_program)
        )

    # -----------------------------------------------------------------
    # ROS callbacks
    # -----------------------------------------------------------------
    def _on_sim_state(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f"/sim_state parse failed: {exc}")
            return

        with self._state_lock:
            self._latest_state = data

    def _get_state_snapshot(self) -> Optional[dict[str, Any]]:
        with self._state_lock:
            if self._latest_state is None:
                return None

            return json.loads(json.dumps(self._latest_state))

    # -----------------------------------------------------------------
    # BT XML helpers
    # -----------------------------------------------------------------
    def _get_nodes_by_tag(self, tag: str) -> list[dict[str, Any]]:
        return [node for node in self._bt_program if node["tag"] == tag]

    def _has_node(self, tag: str) -> bool:
        return any(node["tag"] == tag for node in self._bt_program)

    def _get_pick_node(self) -> dict[str, Any]:
        nodes = self._get_nodes_by_tag("Pick")
        if not nodes:
            raise RuntimeError("BT XML has no <Pick/> node")
        return nodes[0]

    def _get_place_node(self) -> dict[str, Any]:
        nodes = self._get_nodes_by_tag("Place")
        if not nodes:
            raise RuntimeError("BT XML has no <Place/> node")
        return nodes[0]

    def _get_reach_nodes(self) -> list[dict[str, Any]]:
        return self._get_nodes_by_tag("Reach")

    # -----------------------------------------------------------------
    # State helpers
    # -----------------------------------------------------------------
    def _robot_is_available(self, robot_id: int, state: dict[str, Any]) -> bool:
        if robot_id in self._active_robots:
            return False

        robot_states = state.get("robot_states", {})
        rstate = robot_states.get(str(robot_id), robot_states.get(robot_id))

        if rstate is None:
            return True

        status = str(rstate.get("status", "IDLE")).upper()
        holding = rstate.get("holding", None)

        if status != "IDLE":
            return False

        if holding is not None:
            return False

        return True

    def _cube_is_held_or_moving(
        self,
        cube_id: str,
        cube_state: dict[str, Any],
        state: dict[str, Any],
    ) -> bool:
        """
        cube_states에 held_by/status가 있으면 우선 사용.
        없으면 robot_states의 holding을 이용해 추론한다.
        """
        held_by = cube_state.get("held_by", None)
        status = str(cube_state.get("status", "idle")).lower()

        if held_by is not None:
            return True

        if status in {"held", "moving", "picked"}:
            return True

        obj_name = cube_id_to_obj_name(cube_id)

        if obj_name is None:
            return False

        robot_states = state.get("robot_states", {})

        for _, rstate in robot_states.items():
            if rstate.get("holding", None) == obj_name:
                return True

        return False

    # -----------------------------------------------------------------
    # SelectContributableCube equivalent
    # -----------------------------------------------------------------
    def _find_candidate_for_robot(
        self,
        robot_id: int,
        state: dict[str, Any],
    ) -> Optional[Candidate]:
        cube_states = state.get("cube_states", {})
        reachable_zones = get_reachable_zones(robot_id)

        for cube_id, cube_state in cube_states.items():
            if self._cube_is_held_or_moving(cube_id, cube_state, state):
                continue

            try:
                current = int(cube_state["current"])
                goal = int(cube_state["goal"])
            except Exception:
                continue

            if current not in reachable_zones:
                continue

            if current == goal:
                continue

            current_dist = manhattan_distance(current, goal)

            candidate_zones: list[tuple[int, int]] = []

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

            return Candidate(
                robot_id=robot_id,
                cube_id=str(cube_id),
                current_zone=int(current),
                closer_zone=int(closer_zone),
                goal_zone=int(goal),
            )

        return None

    def _compute_all_candidates(
        self,
        state: dict[str, Any],
    ) -> dict[int, Candidate]:
        candidates: dict[int, Candidate] = {}

        if not self._has_node("SelectContributableCube"):
            self.get_logger().error("BT XML has no <SelectContributableCube/>")
            return candidates

        for robot_id in range(1, TOTAL_ROBOTS + 1):
            if not self._robot_is_available(robot_id, state):
                continue

            candidate = self._find_candidate_for_robot(robot_id, state)

            if candidate is not None:
                candidates[robot_id] = candidate

        return candidates

    # -----------------------------------------------------------------
    # AllocationCheck equivalent
    # -----------------------------------------------------------------
    def _is_conflict(self, a: Candidate, b: Candidate) -> bool:
        same_cube = a.cube_id == b.cube_id
        same_current = a.current_zone == b.current_zone
        same_closer = a.closer_zone == b.closer_zone

        # swap/cross movement도 충돌 가능성으로 본다.
        cross_zone = (
            a.current_zone == b.closer_zone
            or a.closer_zone == b.current_zone
        )

        return same_cube or same_current or same_closer or cross_zone

    def _resolve_allocation(
        self,
        candidates: dict[int, Candidate],
    ) -> dict[int, Candidate]:
        if not self._has_node("AllocationCheck"):
            self.get_logger().error("BT XML has no <AllocationCheck/>")
            return {}

        if not candidates:
            return {}

        robot_ids = sorted(candidates.keys())

        parent = {rid: rid for rid in robot_ids}

        def find(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a: int, b: int):
            ra = find(a)
            rb = find(b)

            if ra == rb:
                return

            if ra < rb:
                parent[rb] = ra
            else:
                parent[ra] = rb

        for i, ra in enumerate(robot_ids):
            for rb in robot_ids[i + 1:]:
                if self._is_conflict(candidates[ra], candidates[rb]):
                    union(ra, rb)

        groups: dict[int, list[int]] = {}

        for rid in robot_ids:
            root = find(rid)
            groups.setdefault(root, []).append(rid)

        winners: dict[int, Candidate] = {}

        for _, group in groups.items():
            winner_id = min(group)
            winners[winner_id] = candidates[winner_id]

        return winners

    # -----------------------------------------------------------------
    # Action execution
    # -----------------------------------------------------------------
    def _send_bt_action_blocking(
        self,
        client: ActionClient,
        action_type,
        robot_id: int,
        zone_id: int,
        label: str,
    ) -> tuple[bool, str]:
        if not client.wait_for_server(timeout_sec=5.0):
            return False, f"{label}_SERVER_NOT_AVAILABLE"

        goal = action_type.Goal()
        goal.robot_id = int(robot_id)
        goal.zone_id = int(zone_id)

        goal_event = threading.Event()
        goal_box: dict[str, Any] = {"handle": None, "error": None}

        def _on_goal_response(future):
            try:
                goal_box["handle"] = future.result()
            except Exception as exc:
                goal_box["error"] = exc
            finally:
                goal_event.set()

        future = client.send_goal_async(goal)
        future.add_done_callback(_on_goal_response)

        if not goal_event.wait(timeout=10.0):
            return False, f"{label}_GOAL_RESPONSE_TIMEOUT"

        if goal_box["error"] is not None:
            return False, f"{label}_GOAL_RESPONSE_ERROR:{goal_box['error']}"

        goal_handle = goal_box["handle"]

        if goal_handle is None:
            return False, f"{label}_GOAL_HANDLE_NONE"

        if not goal_handle.accepted:
            return False, f"{label}_REJECTED"

        result_event = threading.Event()
        result_box: dict[str, Any] = {"wrapper": None, "error": None}

        def _on_result(future):
            try:
                result_box["wrapper"] = future.result()
            except Exception as exc:
                result_box["error"] = exc
            finally:
                result_event.set()

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(_on_result)

        if not result_event.wait(timeout=ACTION_TIMEOUT_SEC):
            return False, f"{label}_RESULT_TIMEOUT"

        if result_box["error"] is not None:
            return False, f"{label}_RESULT_ERROR:{result_box['error']}"

        wrapper = result_box["wrapper"]

        if wrapper is None:
            return False, f"{label}_RESULT_NONE"

        result = wrapper.result

        return bool(result.success), str(result.message)

    def _execute_candidate(self, candidate: Candidate) -> ExecutionResult:
        robot_id = candidate.robot_id

        if not self._has_node("Pick") or not self._has_node("Place"):
            return ExecutionResult(
                robot_id=robot_id,
                cube_id=candidate.cube_id,
                current_zone=candidate.current_zone,
                closer_zone=candidate.closer_zone,
                pick_ok=False,
                place_ok=False,
                message="BT XML does not contain Pick/Place",
            )

        pick_node = self._get_pick_node()
        place_node = self._get_place_node()

        pick_cube_key = normalize_xml_var(
            pick_node["attrs"].get("cube", "target_cube")
        )
        place_zone_key = normalize_xml_var(
            place_node["attrs"].get("zone", "closer_zone")
        )

        if pick_cube_key != "target_cube":
            return ExecutionResult(
                robot_id=robot_id,
                cube_id=candidate.cube_id,
                current_zone=candidate.current_zone,
                closer_zone=candidate.closer_zone,
                pick_ok=False,
                place_ok=False,
                message=f"Unsupported Pick cube attr: {pick_cube_key}",
            )

        if place_zone_key != "closer_zone":
            return ExecutionResult(
                robot_id=robot_id,
                cube_id=candidate.cube_id,
                current_zone=candidate.current_zone,
                closer_zone=candidate.closer_zone,
                pick_ok=False,
                place_ok=False,
                message=f"Unsupported Place zone attr: {place_zone_key}",
            )

        with self._state_lock:
            self._active_robots.add(robot_id)

        try:
            self.get_logger().info(
                f"[EXECUTE] R{robot_id}: "
                f"{candidate.cube_id} pick {candidate.current_zone} "
                f"-> place {candidate.closer_zone}"
            )

            # Reach nodes are semantic in the original bt_nodes.py.
            # 실제 motion은 BTPick/BTPlace 내부 low-level sequence가 수행한다.

            pick_ok, pick_msg = self._send_bt_action_blocking(
                self._pick_client,
                BTPick,
                robot_id,
                candidate.current_zone,
                "BTPick",
            )

            if not pick_ok:
                return ExecutionResult(
                    robot_id=robot_id,
                    cube_id=candidate.cube_id,
                    current_zone=candidate.current_zone,
                    closer_zone=candidate.closer_zone,
                    pick_ok=False,
                    place_ok=False,
                    message=f"pick failed: {pick_msg}",
                )

            place_ok, place_msg = self._send_bt_action_blocking(
                self._place_client,
                BTPlace,
                robot_id,
                candidate.closer_zone,
                "BTPlace",
            )

            return ExecutionResult(
                robot_id=robot_id,
                cube_id=candidate.cube_id,
                current_zone=candidate.current_zone,
                closer_zone=candidate.closer_zone,
                pick_ok=True,
                place_ok=place_ok,
                message=place_msg,
            )

        finally:
            with self._state_lock:
                self._active_robots.discard(robot_id)

    # -----------------------------------------------------------------
    # Main loop
    # -----------------------------------------------------------------
    def run_loop(self):
        self.get_logger().info("Waiting for /sim_state...")

        while rclpy.ok():
            state = self._get_state_snapshot()

            if state is not None and state.get("cube_states"):
                break

            time.sleep(0.2)

        cycle_idx = 0

        while rclpy.ok():
            cycle_idx += 1
            state = self._get_state_snapshot()

            if state is None:
                time.sleep(CYCLE_PERIOD_SEC)
                continue

            cube_states = state.get("cube_states", {})

            if not cube_states:
                self.get_logger().info("[CYCLE] no cube_states yet")
                time.sleep(CYCLE_PERIOD_SEC)
                continue

            candidates = self._compute_all_candidates(state)

            if not candidates:
                self.get_logger().info(
                    f"[CYCLE {cycle_idx}] no contributable candidates"
                )
                time.sleep(CYCLE_PERIOD_SEC)
                continue

            self.get_logger().info("=" * 70)
            self.get_logger().info(f"[CYCLE {cycle_idx}] candidates")

            for rid in sorted(candidates.keys()):
                c = candidates[rid]
                self.get_logger().info(
                    f"  R{rid}: {c.cube_id} "
                    f"{c.current_zone} -> {c.closer_zone} "
                    f"(goal={c.goal_zone})"
                )

            winners = self._resolve_allocation(candidates)

            self.get_logger().info(f"[CYCLE {cycle_idx}] winners")

            for rid in sorted(winners.keys()):
                c = winners[rid]
                self.get_logger().info(
                    f"  R{rid} WIN: {c.cube_id} "
                    f"{c.current_zone} -> {c.closer_zone}"
                )

            if not winners:
                time.sleep(CYCLE_PERIOD_SEC)
                continue

            results: list[ExecutionResult] = []

            with ThreadPoolExecutor(max_workers=len(winners)) as pool:
                future_map = {
                    pool.submit(self._execute_candidate, candidate): candidate
                    for candidate in winners.values()
                }

                for future in as_completed(future_map):
                    try:
                        results.append(future.result())
                    except Exception as exc:
                        c = future_map[future]
                        results.append(
                            ExecutionResult(
                                robot_id=c.robot_id,
                                cube_id=c.cube_id,
                                current_zone=c.current_zone,
                                closer_zone=c.closer_zone,
                                pick_ok=False,
                                place_ok=False,
                                message=f"execution exception: {exc}",
                            )
                        )

            self.get_logger().info(f"[CYCLE {cycle_idx}] execution results")

            for result in sorted(results, key=lambda r: r.robot_id):
                self.get_logger().info(
                    f"  R{result.robot_id}: {result.cube_id} "
                    f"{result.current_zone}->{result.closer_zone}, "
                    f"pick={result.pick_ok}, place={result.place_ok}, "
                    f"msg={result.message}"
                )

            time.sleep(POST_EXECUTION_SETTLE_SEC)


def main(args=None):
    rclpy.init(args=args)

    node = SwarmBTRunner()

    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)

    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True,
    )
    spin_thread.start()

    try:
        node.run_loop()

    except KeyboardInterrupt:
        pass

    finally:
        executor.shutdown()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
