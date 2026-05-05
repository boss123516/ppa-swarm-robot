"""
swarm_pipeline.py
=================

NL 명령을 받아 Swarm Robot Identical BT를 생성하고,
py_bt_ros 실행용 default_bt.xml로 export하는 파이프라인.

역할:
    1. NL → TaskSpec
    2. TaskSpec → A* GlobalPlan
    3. GlobalPlan → Instance-Specific BT 9개
    4. Instance BTs → ProblemSolvingBT.xml
    5. ProblemSolvingBT.xml → IdenticalBT.xml
    6. IdenticalBT.xml → py_bt_ros/scenarios/swarm_robot/default_bt.xml
    7. /task_spec publish

주의:
    이 파일은 BT를 tick하지 않는다.
    실제 BT 실행은 py_bt_ros/main.py가 담당한다.
"""

from __future__ import annotations

import json
import os
import re
import xml.etree.ElementTree as ET
from xml.dom import minidom

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from nl_parser import parse_nl_command
from astar_planner import generate_global_plan
from bt_generator import generate_bt_files
from bt_synthesizer import (
    synthesize_problem_solving_bt,
    synthesize_identical_bt,
)


# 현재 swarm-robot-bt/swarm-robot-bt 기준 상대 경로
IDENTICAL_BT_FILE = "IdenticalBT.xml"
TASK_SPEC_FILE = "task_spec.json"
GLOBAL_PLAN_FILE = "global_plan.json"

# py_bt_ros 실행 엔진이 읽을 XML 위치
PY_BT_ROS_DEFAULT_BT_PATH = os.path.expanduser(
    "~/swarm-robot-bt/py_bt_ros/scenarios/swarm_robot/default_bt.xml"
)


def _pretty_xml(elem: ET.Element) -> str:
    rough = ET.tostring(elem, encoding="utf-8")
    parsed = minidom.parseString(rough)
    return parsed.toprettyxml(indent="  ")


def _strip_xml_declaration(text: str) -> str:
    return re.sub(r"<\?xml[^?]*\?>\s*", "", text).strip()


def export_identical_bt_to_py_bt_ros(
    src_path: str = IDENTICAL_BT_FILE,
    dst_path: str = PY_BT_ROS_DEFAULT_BT_PATH,
) -> None:
    """
    bt_synthesizer.py가 만든 IdenticalBT.xml을
    py_bt_ros가 읽을 수 있는 default_bt.xml 형식으로 변환한다.

    입력 예:
        <IdenticalBT>
          <Sequence>
            ...
          </Sequence>
        </IdenticalBT>

    출력 예:
        <root BTCPP_format="4">
          <BehaviorTree ID="swarm_robot_identical_bt">
            <Sequence>
              ...
            </Sequence>
          </BehaviorTree>
        </root>
    """
    if not os.path.exists(src_path):
        raise FileNotFoundError(f"{src_path} 없음. 먼저 IdenticalBT.xml을 생성해야 함.")

    with open(src_path, "r", encoding="utf-8") as f:
        raw = _strip_xml_declaration(f.read())

    src_root = ET.fromstring(raw)

    # case 1: <IdenticalBT><Sequence>...</Sequence></IdenticalBT>
    if src_root.tag == "IdenticalBT":
        children = list(src_root)
        if not children:
            raise ValueError("IdenticalBT.xml 안에 child node가 없음.")
        bt_body = children[0]

    # case 2: 이미 <Sequence>...</Sequence>만 있는 경우
    elif src_root.tag in {"Sequence", "Selector", "ReactiveSequence", "ReactiveFallback"}:
        bt_body = src_root

    # case 3: 이미 py_bt_ros 형태인 경우
    elif src_root.tag == "root":
        os.makedirs(os.path.dirname(dst_path), exist_ok=True)
        with open(dst_path, "w", encoding="utf-8") as f:
            f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
            f.write(raw)
        print(f"[EXPORT] 이미 root 형식 → {dst_path}")
        return

    else:
        raise ValueError(f"지원하지 않는 IdenticalBT root tag: {src_root.tag}")

    root = ET.Element("root", {"BTCPP_format": "4"})
    behavior_tree = ET.SubElement(root, "BehaviorTree", {"ID": "swarm_robot_identical_bt"})
    behavior_tree.append(bt_body)

    xml_text = _pretty_xml(root)

    os.makedirs(os.path.dirname(dst_path), exist_ok=True)
    with open(dst_path, "w", encoding="utf-8") as f:
        f.write(xml_text)

    print(f"[EXPORT] {src_path} → {dst_path}")


def run_generation_pipeline(user_input: str) -> dict:
    """
    NL 입력을 받아 BT XML 생성까지 수행한다.
    """
    print("\n" + "=" * 60)
    print("  [SWARM PIPELINE] 시작")
    print("=" * 60)

    # Step 1: NL → TaskSpec
    print("\n[Step 1] NL → TaskSpec 파싱 중...")
    task_spec = parse_nl_command(user_input)
    print(f"[Step 1] 완료: {json.dumps(task_spec, ensure_ascii=False)}")

    with open(TASK_SPEC_FILE, "w", encoding="utf-8") as f:
        json.dump(task_spec, f, indent=2, ensure_ascii=False)

    # Step 2: TaskSpec → GlobalPlan
    print("\n[Step 2] A* GlobalPlan 생성 중...")
    global_plan = generate_global_plan(task_spec)
    print(f"[Step 2] 완료: {json.dumps(global_plan, ensure_ascii=False)}")

    with open(GLOBAL_PLAN_FILE, "w", encoding="utf-8") as f:
        json.dump(global_plan, f, indent=2, ensure_ascii=False)

    # Step 3: GlobalPlan → Instance-Specific BT 9개
    print("\n[Step 3] Instance-Specific BT 생성 중...")
    generate_bt_files(global_plan, task_spec)
    print("[Step 3] 완료")

    # Step 4: Instance BTs → ProblemSolvingBT.xml
    print("\n[Step 4] ProblemSolvingBT 합성 중...")
    synthesize_problem_solving_bt()
    print("[Step 4] 완료")

    # Step 5: ProblemSolvingBT.xml → IdenticalBT.xml
    print("\n[Step 5] IdenticalBT 합성 중...")
    synthesize_identical_bt()
    print("[Step 5] 완료")

    # Step 6: IdenticalBT.xml → py_bt_ros/scenarios/swarm_robot/default_bt.xml
    print("\n[Step 6] py_bt_ros default_bt.xml export 중...")
    export_identical_bt_to_py_bt_ros()
    print("[Step 6] 완료")

    print("\n" + "=" * 60)
    print("  [SWARM PIPELINE] 완료")
    print("=" * 60)
    print(f"  task_spec      : {TASK_SPEC_FILE}")
    print(f"  global_plan    : {GLOBAL_PLAN_FILE}")
    print(f"  IdenticalBT    : {IDENTICAL_BT_FILE}")
    print(f"  py_bt_ros XML  : {PY_BT_ROS_DEFAULT_BT_PATH}")
    print("=" * 60 + "\n")

    return task_spec


class TaskSpecPublisher(Node):
    """
    생성된 task_spec을 /task_spec으로 한 번 publish하는 ROS2 node.
    """

    def __init__(self, task_spec: dict):
        super().__init__("swarm_pipeline_task_spec_publisher")
        self.task_spec = task_spec
        self.pub = self.create_publisher(String, "/task_spec", 10)
        self.done = False
        self.timer = self.create_timer(1.0, self._publish_once)

    def _publish_once(self):
        if self.done:
            return

        msg = String()
        msg.data = json.dumps(self.task_spec)

        self.pub.publish(msg)
        self.get_logger().info(f"/task_spec publish 완료: {msg.data}")

        self.done = True
        self.timer.cancel()


def publish_task_spec_once(task_spec: dict) -> None:
    """
    /task_spec을 한 번 publish한다.
    sim_action_server가 켜져 있어야 실제 spawn이 된다.
    """
    rclpy.init()
    node = TaskSpecPublisher(task_spec)

    try:
        # timer가 한 번 실행될 시간을 줌
        end_time = node.get_clock().now().nanoseconds + int(2.0 * 1e9)

        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.get_clock().now().nanoseconds > end_time:
                break

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    user_input = input("NL 명령 입력 > ").strip()

    if not user_input:
        print("[ERROR] 입력이 비어있습니다.")
        return

    task_spec = run_generation_pipeline(user_input)

    print("\n[Step 7] /task_spec publish 중...")
    publish_task_spec_once(task_spec)
    print("[Step 7] 완료")


if __name__ == "__main__":
    main()