from __future__ import annotations

import argparse
import json
import xml.etree.ElementTree as ET
from typing import Any, Dict, List


def _load_json_file(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _requested_goals(plan: Dict[str, Any]) -> List[Dict[str, str]]:
    goals: List[Dict[str, str]] = []
    for ga in plan.get("task_context", {}).get("goal_assignments", []):
        item_id = ga.get("item_id")
        target_cell = ga.get("target_cell")
        if item_id and target_cell:
            goals.append({"item_id": str(item_id), "cell_id": str(target_cell)})
    return goals


def _append_termination_condition(parent_el: ET.Element, plan: Dict[str, Any]) -> None:
    """종료 조건: AllGoalsSatisfied (ROS topic의 all_goals_satisfied 필드로 판단)"""
    ET.SubElement(parent_el, "AllGoalsSatisfied")


def _executed_actions(plan: Dict[str, Any]) -> List[Dict[str, Any]]:
    actions = list(plan.get("executed_actions", []))
    actions.sort(key=lambda x: int(x.get("action_index", 999999)))
    return actions


def _append_action(parent_el: ET.Element, primitive_action: Dict[str, Any]) -> None:
    name = primitive_action.get("name")
    robot_id = primitive_action.get("robot_id")
    cell_id = primitive_action.get("cell_id")

    if name == "Reach":
        ET.SubElement(parent_el, "Reach", {"robot_id": str(robot_id), "cell_id": str(cell_id)})
    elif name == "Pick":
        ET.SubElement(parent_el, "Pick", {"robot_id": str(robot_id)})
    elif name == "Place":
        ET.SubElement(parent_el, "Place", {"robot_id": str(robot_id)})
    else:
        raise ValueError(f"Unsupported primitive action: {name}")


def _append_tree_nodes_model(root_el: ET.Element) -> None:
    model = ET.SubElement(root_el, "TreeNodesModel")
    for cid in ["AllGoalsSatisfied", "ItemAt", "IsHolding", "IsRobotAt", "IsCollisionFree"]:
        ET.SubElement(model, "Condition", {"ID": cid, "editable": "true"})
    for aid in ["Reach", "Pick", "Place"]:
        ET.SubElement(model, "Action", {"ID": aid, "editable": "true"})


def build_step_bt_xml(
    plan: Dict[str, Any],
    *,
    tree_id: str = "robot-grid-step",
) -> str:
    """
    BT 구조:
    ReactiveFallback
      ├── AllGoalsSatisfied       ← 종료 조건 (ROS가 판단)
      └── Sequence
            ├── Action1 (Reach/Pick/Place)
            ├── Action2
            └── ...
    """
    root_el = ET.Element("root", {"BTCPP_format": "4"})
    bt_el = ET.SubElement(root_el, "BehaviorTree", {"ID": tree_id})
    fallback_el = ET.SubElement(bt_el, "ReactiveFallback")

    # 종료 조건: AllGoalsSatisfied
    _append_termination_condition(fallback_el, plan)

    # 액션 시퀀스
    action_seq = ET.SubElement(fallback_el, "Sequence")
    for entry in _executed_actions(plan):
        _append_action(action_seq, entry.get("primitive_action", {}))

    _append_tree_nodes_model(root_el)
    ET.indent(ET.ElementTree(root_el), space="  ")
    xml_text = ET.tostring(root_el, encoding="unicode")
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + xml_text


def main() -> None:
    parser = argparse.ArgumentParser(description="STEP BT compiler — sequential")
    parser.add_argument("--run-file", type=str, default="result_step.json")
    parser.add_argument("--run-json", type=str, default="")
    parser.add_argument("--tree-id", type=str, default="robot-grid-step")
    parser.add_argument("--allow-partial", action="store_true")
    parser.add_argument("--output", type=str, default="")
    args = parser.parse_args()

    plan = json.loads(args.run_json) if args.run_json else _load_json_file(args.run_file)

    if not args.allow_partial and not bool(plan.get("requested_goals_satisfied", False)):
        raise RuntimeError(
            "step_runner output did not satisfy requested goals. "
            "Pass --allow-partial to force XML emission."
        )

    xml_text = build_step_bt_xml(plan, tree_id=args.tree_id)

    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(xml_text)
            f.write("\n")

    print(xml_text)


if __name__ == "__main__":
    main()
