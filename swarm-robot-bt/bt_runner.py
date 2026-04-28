"""
bt_runner.py
============
ROS2 기반 Identical BT 실행 노드.

실행 순서:
    1. ros2 run omx_sim sim_action_server
    2. ros2 run omx_sim bt_action_server
    3. python3 bt_runner.py  → NL 입력 프롬프트 뜸

전체 파이프라인:
    NL 입력
    → nl_parser       : TaskSpec 생성
    → astar_planner   : GlobalPlan 생성
    → bt_generator    : Instance-Specific BT 9개 생성
    → bt_synthesizer  : ProblemSolvingBT 합성
    → bt_synthesizer  : IdenticalBT 합성
    → /task_spec publish
    → Sim이 cube spawn
    → /sim_state subscribe
    → BT tick 시작
"""

from __future__ import annotations

import json
import os

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String, Int32

import py_trees

from omx_sim_interfaces.action import BTPick, BTPlace, BTReach

from state_cache import CubeStateCache, PlannedMovesCache

from bt_synthesizer import (
    build_all_identical_bts,
    synthesize_problem_solving_bt,
    synthesize_identical_bt,
)

from bt_nodes import Reach, Pick, Place

from nl_parser import parse_nl_command
from astar_planner import generate_global_plan
from bt_generator import generate_bt_files


# OMX low-level Pick/Place sequence가 약 8~10초 걸리므로 10초 tick 사용
BT_TICK_PERIOD_MS = 10000

# /task_spec을 여러 번 publish하면 Sim이 cube를 hide/spawn 반복하므로 1번만 publish
TASK_SPEC_PUBLISH_ATTEMPTS = 1

# True  : 기존 ProblemSolvingBT.xml / IdenticalBT.xml 재사용
# False : NL 입력마다 Instance BT → ProblemSolvingBT → IdenticalBT 새로 생성
USE_CACHED_BT = False


def run_pipeline(user_input: str) -> dict:
    """
    NL 입력 → TaskSpec → A* GlobalPlan → BT XML 생성까지 수행.

    USE_CACHED_BT = False:
        매번 새로 생성:
        1. Instance-Specific BT 9개
        2. ProblemSolvingBT.xml
        3. IdenticalBT.xml

    USE_CACHED_BT = True:
        기존 ProblemSolvingBT.xml / IdenticalBT.xml 재사용.
        단, 파일이 없으면 에러.
    """
    print("\n" + "=" * 60)
    print("  [PIPELINE] 시작")
    print("=" * 60)

    # Step 1: NL → TaskSpec
    print("\n[Step 1] NL → TaskSpec 파싱 중...")
    task_spec = parse_nl_command(user_input)
    print(f"[Step 1] 완료: {json.dumps(task_spec, ensure_ascii=False)}")

    with open("task_spec.json", "w", encoding="utf-8") as f:
        json.dump(task_spec, f, indent=2, ensure_ascii=False)

    # Step 2: TaskSpec → GlobalPlan
    print("\n[Step 2] A* GlobalPlan 생성 중...")
    global_plan = generate_global_plan(task_spec)
    print(f"[Step 2] 완료: {json.dumps(global_plan, ensure_ascii=False)}")

    with open("global_plan.json", "w", encoding="utf-8") as f:
        json.dump(global_plan, f, indent=2, ensure_ascii=False)

    # ──────────────────────────────────────────────
    # Cached mode: 기존 BT XML 재사용
    # ──────────────────────────────────────────────
    if USE_CACHED_BT:
        print("\n[Cached Mode] Claude API 호출 생략")
        print("[Cached Mode] 기존 ProblemSolvingBT.xml / IdenticalBT.xml 재사용")

        required_files = [
            "ProblemSolvingBT.xml",
            "IdenticalBT.xml",
        ]

        missing = [
            path for path in required_files
            if not os.path.exists(path)
        ]

        if missing:
            raise FileNotFoundError(
                "[Cached Mode ERROR] 필요한 BT XML 파일이 없습니다: "
                + ", ".join(missing)
                + "\nUSE_CACHED_BT=False로 바꿔서 새로 생성하세요."
            )

        print("\n" + "=" * 60)
        print("  [PIPELINE] 완료 → ROS2 BT Runner 시작")
        print("=" * 60 + "\n")

        return task_spec

    # ──────────────────────────────────────────────
    # Full generation mode: 매번 BT XML 새로 생성
    # ──────────────────────────────────────────────
    print("\n[Full Mode] BT XML 새로 생성 시작")

    # Step 3: GlobalPlan → Instance-Specific BT 9개
    print("\n[Step 3] Instance-Specific BT 생성 중...")
    generate_bt_files(global_plan, task_spec)
    print("[Step 3] 완료")

    # Step 4: Instance BT 9개 → ProblemSolvingBT.xml
    print("\n[Step 4] ProblemSolvingBT 합성 중...")
    synthesize_problem_solving_bt()
    print("[Step 4] 완료")

    # Step 5: ProblemSolvingBT + ContributionCheck + SafetyCheck → IdenticalBT.xml
    print("\n[Step 5] IdenticalBT 합성 중...")
    synthesize_identical_bt()
    print("[Step 5] 완료")

    required_files = [
        "ProblemSolvingBT.xml",
        "IdenticalBT.xml",
    ]

    missing = [
        path for path in required_files
        if not os.path.exists(path)
    ]

    if missing:
        raise FileNotFoundError(
            "[Full Mode ERROR] BT XML 생성 실패: "
            + ", ".join(missing)
        )

    print("\n" + "=" * 60)
    print("  [PIPELINE] 완료 → ROS2 BT Runner 시작")
    print("=" * 60 + "\n")

    return task_spec


class BTRunner(Node):
    """
    9대 로봇의 Identical BT를 ROS2 timer로 tick하는 노드.

    역할:
        - /task_spec publish
        - /sim_state subscribe
        - /robot_i/planned_move pub/sub
        - bt/reach, bt/pick, bt/place action client 연결
        - 9대 Identical BT tick
    """

    def __init__(self, task_spec: dict):
        super().__init__("bt_runner")

        self.cb = ReentrantCallbackGroup()
        self._task_spec = task_spec

        # ──────────────────────────────────────────────
        # State caches
        # ──────────────────────────────────────────────
        self._cube_cache = CubeStateCache()
        self._planned_moves_cache = PlannedMovesCache()

        # ──────────────────────────────────────────────
        # /task_spec publisher
        # ──────────────────────────────────────────────
        self._task_spec_pub = self.create_publisher(
            String,
            "task_spec",
            10,
        )

        self._task_spec_publish_count = 0
        self._task_spec_timer = self.create_timer(
            1.0,
            self._publish_task_spec,
            callback_group=self.cb,
        )

        # ──────────────────────────────────────────────
        # /sim_state subscriber
        # ──────────────────────────────────────────────
        self.create_subscription(
            String,
            "sim_state",
            self._on_sim_state,
            10,
            callback_group=self.cb,
        )

        # ──────────────────────────────────────────────
        # /robot_{id}/planned_move pub/sub
        # ──────────────────────────────────────────────
        self._planned_move_pubs = {}

        for robot_id in range(1, 10):
            topic_name = f"/robot_{robot_id}/planned_move"

            self._planned_move_pubs[robot_id] = self.create_publisher(
                Int32,
                topic_name,
                10,
            )

            self.create_subscription(
                Int32,
                topic_name,
                lambda msg, rid=robot_id: self._on_planned_move(rid, msg),
                10,
                callback_group=self.cb,
            )

        # ──────────────────────────────────────────────
        # BT Action Clients
        # ──────────────────────────────────────────────
        self._bt_pick_clients = {}
        self._bt_place_clients = {}
        self._bt_reach_clients = {}

        for robot_id in range(1, 10):
            self._bt_pick_clients[robot_id] = ActionClient(
                self,
                BTPick,
                "bt/pick",
                callback_group=self.cb,
            )

            self._bt_place_clients[robot_id] = ActionClient(
                self,
                BTPlace,
                "bt/place",
                callback_group=self.cb,
            )

            self._bt_reach_clients[robot_id] = ActionClient(
                self,
                BTReach,
                "bt/reach",
                callback_group=self.cb,
            )

        # ──────────────────────────────────────────────
        # Build Identical BTs
        # ──────────────────────────────────────────────
        self.get_logger().info("Identical BT 빌드 중...")

        self._bts = build_all_identical_bts(
            self._cube_cache,
            self._planned_moves_cache,
        )

        for robot_id, bt in self._bts.items():
            bt.setup_with_descendants()

            for node in bt.iterate():
                if isinstance(node, Reach):
                    # 현재 Reach는 semantic node라 실제 client를 쓰지 않지만,
                    # 기존 구조 호환을 위해 주입은 유지한다.
                    node._reach_client = self._bt_reach_clients[node.robot_id]

                elif isinstance(node, Pick):
                    node._pick_client = self._bt_pick_clients[node.robot_id]

                elif isinstance(node, Place):
                    node._place_client = self._bt_place_clients[node.robot_id]

        self.get_logger().info("9대 Identical BT 준비 완료")

        # ──────────────────────────────────────────────
        # BT tick timer
        # ──────────────────────────────────────────────
        self._tick_count = 0
        self._tick_timer = self.create_timer(
            BT_TICK_PERIOD_MS / 1000.0,
            self._tick_all,
            callback_group=self.cb,
        )

        self.get_logger().info(
            f"BTRunner 준비 완료. tick 주기: {BT_TICK_PERIOD_MS}ms"
        )

    # ──────────────────────────────────────────────
    # /task_spec publish
    # ──────────────────────────────────────────────
    def _publish_task_spec(self):
        """
        Sim이 cube spawn할 수 있도록 /task_spec을 publish한다.

        task_spec은 한 번만 publish한다.
        여러 번 publish하면 Sim이 cube를 hide/spawn 반복할 수 있다.
        """
        if self._task_spec_publish_count >= TASK_SPEC_PUBLISH_ATTEMPTS:
            self._task_spec_timer.cancel()
            return

        msg = String()
        msg.data = json.dumps(self._task_spec)

        self._task_spec_pub.publish(msg)
        self._task_spec_publish_count += 1

        self.get_logger().info(
            f"[PIPELINE] /task_spec publish "
            f"({self._task_spec_publish_count}/{TASK_SPEC_PUBLISH_ATTEMPTS}): {msg.data}"
        )

        if self._task_spec_publish_count >= TASK_SPEC_PUBLISH_ATTEMPTS:
            self._task_spec_timer.cancel()

    # ──────────────────────────────────────────────
    # ROS callbacks
    # ──────────────────────────────────────────────
    def _on_sim_state(self, msg: String):
        """
        /sim_state 수신.

        기대 포맷:
        {
          "cube_states": {
            "C1": {"current": 4, "goal": 11}
          },
          "zone_objects": {...},
          "robot_states": {...}
        }
        """
        try:
            data = json.loads(msg.data)
            cube_states = data.get("cube_states", {})

            if cube_states:
                self._cube_cache.update(cube_states)

        except Exception as e:
            self.get_logger().error(f"/sim_state 파싱 오류: {e}")

    def _on_planned_move(self, robot_id: int, msg: Int32):
        """
        /robot_i/planned_move 수신.
        SafetyCheck에서 이웃 로봇의 planned move를 확인하는 데 사용.
        """
        self._planned_moves_cache.set(robot_id, msg.data)

    # ──────────────────────────────────────────────
    # BT tick loop
    # ──────────────────────────────────────────────
    def _tick_all(self):
        self._tick_count += 1
        self.get_logger().info(f"── Tick {self._tick_count} ──")

        if self._cube_cache.is_empty():
            self.get_logger().warn("cube_cache 비어있음. /sim_state 대기 중...")
            return

        if self._cube_cache.all_at_goal():
            self.get_logger().info(
                f"모든 cube goal 도달 완료! (총 {self._tick_count} ticks)"
            )
            self._tick_timer.cancel()
            return

        for robot_id in range(1, 10):
            bt = self._bts[robot_id]
            bt.tick_once()
            status = bt.status

            if status == py_trees.common.Status.SUCCESS:
                zone = self._planned_moves_cache.get(robot_id)

                if zone is not None:
                    msg = Int32()
                    msg.data = int(zone)

                    self._planned_move_pubs[robot_id].publish(msg)

                    self.get_logger().info(
                        f"  R{robot_id}: SUCCESS, planned_move={zone}"
                    )
                else:
                    self.get_logger().info(
                        f"  R{robot_id}: SUCCESS"
                    )

            elif status == py_trees.common.Status.RUNNING:
                self.get_logger().info(
                    f"  R{robot_id}: RUNNING"
                )

            elif status == py_trees.common.Status.FAILURE:
                self.get_logger().info(
                    f"  R{robot_id}: WAIT"
                )

        self._planned_moves_cache.clear()


def main(args=None):
    # ──────────────────────────────────────────────
    # Offline pipeline first
    # ──────────────────────────────────────────────
    user_input = input("NL 명령 입력 > ").strip()

    if not user_input:
        print("[ERROR] 입력이 비어있습니다.")
        return

    task_spec = run_pipeline(user_input)

    # ──────────────────────────────────────────────
    # ROS2 runner
    # ──────────────────────────────────────────────
    rclpy.init(args=args)

    node = BTRunner(task_spec)

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()