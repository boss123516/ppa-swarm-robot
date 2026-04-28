"""
main.py
NL 명령 입력 → TaskSpec → A* GlobalPlan → Instance BT 9개 생성 파이프라인.

Step 1: nl_parser.parse_nl_command()   → TaskSpec dict
Step 2: astar_planner.generate_global_plan() → GlobalPlan JSON
Step 3: bt_generator.generate_bt_files()     → Instance-Specific-Local-BTs/*.xml
"""

from __future__ import annotations

import json

from nl_parser import parse_nl_command
from astar_planner import generate_global_plan
from bt_generator import generate_bt_files


def main() -> None:
    # Step 1: NL → TaskSpec
    user_input = input("NL 명령 입력 > ")
    task_spec = parse_nl_command(user_input)

    print("\n[Step 1] TaskSpec 파싱 완료:")
    print(json.dumps(task_spec, indent=2, ensure_ascii=False))

    # Step 2: TaskSpec → GlobalPlan (A*)
    global_plan = generate_global_plan(task_spec)

    print("\n[Step 2] A* GlobalPlan 생성 완료:")
    print(json.dumps(global_plan, indent=2, ensure_ascii=False))

    # Step 3: GlobalPlan → Instance BT XML 9개
    generate_bt_files(global_plan, task_spec)

    # task_spec 저장 → bt_nodes_test.py가 읽어감
    with open("task_spec.json", "w") as f:
        json.dump(task_spec, f, indent=2, ensure_ascii=False)
    print("\n[Step 3] task_spec.json 저장 완료")


if __name__ == "__main__":
    main()