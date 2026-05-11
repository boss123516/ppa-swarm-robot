"""
swarm_bt_runner.py
==================

Synchronized swarm runner for 9 OMX robots.

목적:
    py_bt_ros를 robot_1~robot_9로 9개 띄우는 대신,
    하나의 프로세스에서 R1~R9의 contribution 계산, allocation, execution을
    한 cycle 안에서 동기적으로 처리한다.

구조:
    /sim_state subscribe
        ↓
    모든 robot 후보 계산
        ↓
    conflict resolution
        ↓
    selected robots execute /bt/pick and /bt/place
        ↓
    다음 cycle 반복

실행 전 필요한 노드:
    1. sim_action_server
    2. bt_action_server
    3. /task_spec publish

실행:
    cd ~/swarm-robot-bt/free-swarm-robot-bt
    source .venv/bin/activate
    source /opt/ros/humble/setup.bash
    source ~/swarm-robot-bt/ros2_ws/install/setup.bash
    python3 swarm_bt_runner.py
"""

from __future__ import annotations

import json
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from omx_sim_interfaces.action import BTPick, BTPlace


# ---------------------------------------------------------------------
# Grid configuration
# ---------------------------------------------------------------------
def _read_grid_size() -> int:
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
# Timing policy
# ---------------------------------------------------------------------
CYCLE_PERIOD_SEC = 0.5

# Pick + Place가 너무 길어지는 경우를 막는 안전 timeout.
ACTION_TIMEOUT_SEC = 40.0

# action 완료 후 /sim_state가 갱신될 시간을 조금 준다.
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
# Grid utility
# ---------------------------------------------------------------------
def get_reachable_zones(robot_id: int, grid_size: int = GRID_SIZE) -> list[int]:
    """
    d x d zone grid, (d-1) x (d-1) robot grid 기준 reachable zones 계산.

    4x4 기준:
        R1: [1, 2, 5, 6]
        R2: [2, 3, 6, 7]
        ...
        R9: [11, 12, 15, 16]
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


def cube_id_to_obj_name(cube_id: str) -> Optional[str]:
    """
    sim_action_server의 task spawn 규칙 기준:
        C1 -> obj_task1
        C2 -> obj_task2
        ...

    cube_id가 C<number> 형태가 아니면 None.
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
        self._latest_state: Optional[dict] = None
        self._active_robots: set[int] = set()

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

    def _get_state_snapshot(self) -> Optional[dict]:
        with self._state_lock:
            if self._latest_state is None:
                return None

            # deep copy까지는 필요 없지만, nested dict가 바뀌는 상황 방지용
            return json.loads(json.dumps(self._latest_state))

    # -----------------------------------------------------------------
    # State helpers
    # -----------------------------------------------------------------
    def _robot_is_available(self, robot_id: int, state: dict) -> bool:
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

    def _cube_is_held_or_moving(self, cube_id: str, cube_state: dict, state: dict) -> bool:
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
    # Candidate selection
    # -----------------------------------------------------------------
    def _find_candidate_for_robot(self, robot_id: int, state: dict) -> Optional[Candidate]:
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
                current_zone=current,
                closer_zone=int(closer_zone),
                goal_zone=goal,
            )

        return None

    def _compute_all_candidates(self, state: dict) -> dict[int, Candidate]:
        candidates: dict[int, Candidate] = {}

        for robot_id in range(1, TOTAL_ROBOTS + 1):
            if not self._robot_is_available(robot_id, state):
                continue

            candidate = self._find_candidate_for_robot(robot_id, state)

            if candidate is not None:
                candidates[robot_id] = candidate

        return candidates

    # -----------------------------------------------------------------
    # Allocation
    # -----------------------------------------------------------------
    def _is_conflict(self, a: Candidate, b: Candidate) -> bool:
        same_cube = a.cube_id == b.cube_id
        same_current = a.current_zone == b.current_zone
        same_closer = a.closer_zone == b.closer_zone

        # 서로 이동 방향이 교차하는 경우도 충돌 가능성으로 본다.
        cross_zone = (
            a.current_zone == b.closer_zone
            or a.closer_zone == b.current_zone
        )

        return same_cube or same_current or same_closer or cross_zone

    def _resolve_allocation(self, candidates: dict[int, Candidate]) -> dict[int, Candidate]:
        """
        conflict graph를 만들고, 각 connected component에서 robot_id가 가장 낮은 robot을 winner로 선택.

        결과:
            서로 conflict가 없는 winner set.
        """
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
        goal_box = {"handle": None, "error": None}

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
        result_box = {"wrapper": None, "error": None}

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

        with self._state_lock:
            self._active_robots.add(robot_id)

        try:
            self.get_logger().info(
                f"[EXECUTE] R{robot_id}: "
                f"{candidate.cube_id} pick {candidate.current_zone} "
                f"-> place {candidate.closer_zone}"
            )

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

            # selected winner들을 동시에 실행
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