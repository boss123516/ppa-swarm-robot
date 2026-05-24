from __future__ import annotations

import argparse
import json
from typing import Any, Dict, List, Optional

from step_common import DEFAULT_STATE_TOPIC, get_live_world_state, print_llm_stats
from step_leaf_terminator_pure import evaluate_leaf_node
from step_subgoal_decomposer_pure import propose_next_subgoal
from step_bt_compiler import build_step_bt_xml as build_sequential_bt_xml
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from modules.world_view import WorldView


def _load_json_file(path: str) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _make_blackboard(state: Dict[str, Any]) -> Dict[str, Any]:
    return {"grid_state": state}


def _get_world_view_json(state: Dict[str, Any]) -> str:
    wv = WorldView(_make_blackboard(state))
    if not wv.is_ready():
        return json.dumps(state, indent=2, ensure_ascii=False)
    return wv.format_json()


def _build_observation(state: Dict[str, Any]) -> Dict[str, Any]:
    """LLM에게 전달할 관측값.
    논문 의도: items(현재/목표 위치) + robots(접근 가능 셀) 만 전달.
    LLM이 relay/shared_cells를 스스로 추론하게 함.
    """
    wv_full = json.loads(_get_world_view_json(state))
    return {
        "items": wv_full.get("items", {}),    # 박스 현재 위치 + 목표
        "robots": wv_full.get("robots", {}),  # 로봇별 can_reach 셀 목록
    }


def _infer_current_positions(
    observation: Dict[str, Any],
    executed_actions: List[Dict[str, Any]],
) -> Dict[str, Any]:
    """전체 executed_actions의 Place/Pick 결과로 items[*].at을 업데이트.
    sibling_history가 아닌 self.executed_actions 전체를 사용하므로
    재귀 깊이와 상관없이 모든 완료된 액션이 반영됨.
    LLM이 유추한 결과(Place 완료)를 코드가 기억해서 다음 iteration에 전달.
    """
    items = {k: dict(v) for k, v in observation.get("items", {}).items()}

    for entry in executed_actions:
        prim = entry.get("primitive_action") or {}

        if prim.get("name") == "Place":
            item_id = prim.get("item_id")
            cell_id = prim.get("cell_id")
            if item_id and cell_id and item_id in items:
                items[item_id]["at"] = cell_id
                items[item_id].pop("held_by", None)

        elif prim.get("name") == "Pick":
            item_id = prim.get("item_id")
            robot_id = prim.get("robot_id")
            if item_id and robot_id and item_id in items:
                items[item_id]["held_by"] = robot_id
                items[item_id].pop("at", None)

    return {**observation, "items": items}


def _build_primitives() -> Dict[str, Any]:
    """LLM에게 전달할 primitive 정보 — 코드로 계산하는 것 없이 순수 명세만."""
    return {
        "actions": [
            {
                "name": "Reach",
                "description": "Move robot arm to a target cell within its reachable range.",
            },
            {
                "name": "Pick",
                "description": "Robot grasps the item at its current cell. Robot hand must be empty.",
            },
            {
                "name": "Place",
                "description": "Robot releases held item onto its current cell.",
            },
        ],
        "rules": [
            "A robot can hold at most one item at a time.",
            "Pick requires the robot to have reached the item's cell.",
            "Place requires the robot to be holding an item and to have reached the target cell.",
            "A robot can only Reach cells listed in its can_reach list.",
            "Robot-to-robot relay: Robot A Places item on a shared cell, Robot B Reaches and Picks it.",
            "There is no explicit Transfer primitive — relay is done via Place + Reach + Pick.",
        ],
    }


def _goal_assignments_brief(task_context: Dict[str, Any]) -> List[Dict[str, Any]]:
    return [
        {
            "item_id": ga.get("item_id"),
            "current_cell": ga.get("current_cell"),
            "target_cell": ga.get("target_cell"),
            "already_satisfied": bool(ga.get("already_satisfied", False)),
        }
        for ga in task_context.get("goal_assignments", [])
    ]


def _make_root(task_context: Dict[str, Any]) -> Dict[str, Any]:
    return {
        "id": "root",
        "parent_id": None,
        "text": task_context.get("task_summary", "robot_grid task"),
        "subgoal_type": "task_root",
        "status": "pending",
        "goal_assignments": _goal_assignments_brief(task_context),
    }


def _history_entry(
    node: Dict[str, Any],
    status: str,
    note: Optional[str] = None,
    primitive_action: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    entry = {k: node.get(k) for k in ["id", "parent_id", "text", "subgoal_type",
                                        "item_id", "robot_id", "source_cell", "target_cell", "cell_id"]}
    entry["status"] = status
    if note:
        entry["note"] = note
    if primitive_action:
        entry["primitive_action"] = primitive_action  # _infer_current_positions에서 사용
    return entry


def _touch_node(tree_nodes: Dict[str, Dict[str, Any]], node: Dict[str, Any], parent_id: Optional[str]) -> Dict[str, Any]:
    canonical = dict(node)
    canonical.setdefault("status", "pending")
    canonical.setdefault("children", [])
    canonical["parent_id"] = parent_id
    if canonical["id"] not in tree_nodes:
        tree_nodes[canonical["id"]] = canonical
    else:
        tree_nodes[canonical["id"]].update(canonical)
    if parent_id and canonical["id"] not in tree_nodes[parent_id].setdefault("children", []):
        tree_nodes[parent_id]["children"].append(canonical["id"])
    return tree_nodes[canonical["id"]]


class StepBTPlanner:
    """BT 생성만 담당. 실행은 main.py(bt_runner)가 ROS로 처리."""

    def __init__(
        self,
        *,
        task_context: Dict[str, Any],
        world_state: Dict[str, Any],
        max_depth: int = 8,
        max_children_per_parent: int = 12,
        max_total_iterations: int = 80,
    ) -> None:
        self.task_context = task_context
        self.state = world_state
        self.max_depth = max_depth
        self.max_children_per_parent = max_children_per_parent
        self.max_total_iterations = max_total_iterations

        self.tree_nodes: Dict[str, Dict[str, Any]] = {}
        self.trace: List[Dict[str, Any]] = []
        self.executed_actions: List[Dict[str, Any]] = []
        self.iteration_count = 0

        root = _make_root(task_context)
        self.root = _touch_node(self.tree_nodes, root, None)

    def _record(self, kind: str, payload: Dict[str, Any]) -> None:
        self.trace.append({"step_index": len(self.trace) + 1, "kind": kind, **payload})

    def _solve_parent(
        self,
        *,
        parent_node: Dict[str, Any],
        depth: int,
        previous_same_level_subgoals: Optional[List[Dict[str, Any]]] = None,
    ) -> bool:
        if depth > self.max_depth:
            self._record("depth_limit", {"node_id": parent_node["id"], "depth": depth})
            parent_node["status"] = "failed"
            return False

        sibling_history = previous_same_level_subgoals or []

        for _ in range(self.max_children_per_parent):
            if self.iteration_count >= self.max_total_iterations:
                self._record("iteration_limit", {"node_id": parent_node["id"]})
                parent_node["status"] = "failed"
                return False

            self.iteration_count += 1

            # LLM에게 전달: items + robots(can_reach) 만
            # shared_cells, robots_by_cell 등은 코드가 계산하지 않고 LLM이 추론
            observation = _build_observation(self.state)
            # executed_actions 전체 기반으로 현재 아이템 위치 업데이트
            # (재귀 깊이와 무관하게 모든 완료 액션 반영)
            observation = _infer_current_positions(observation, self.executed_actions)
            primitives = _build_primitives()

            print(f"\n[STEP] iteration={self.iteration_count} observation:\n"
                  f"{json.dumps(observation, indent=2, ensure_ascii=False)}\n")

            decomp = propose_next_subgoal(
                parent_node=parent_node,
                previous_same_level_subgoals=sibling_history,
                observation=observation,
                task_context=self.task_context,
                primitives=primitives,
            )
            self._record("decompose", {
                "parent_id": parent_node["id"],
                "parent_text": parent_node.get("text", ""),
                "done_with_parent": bool(decomp.get("done_with_parent", False)),
                "notes": decomp.get("notes", []),
                "next_subgoal": decomp.get("next_subgoal"),
            })

            if decomp.get("done_with_parent") or decomp.get("next_subgoal") is None:
                parent_node["status"] = "completed"
                return True

            child = _touch_node(self.tree_nodes, decomp["next_subgoal"], parent_node["id"])

            verdict = evaluate_leaf_node(
                current_subgoal=child,
                parent_node=parent_node,
                previous_same_level_subgoals=sibling_history,
                observation=observation,
                primitives=primitives,
                task_context=self.task_context,
            )
            child["leaf_verdict"] = verdict
            self._record("leaf_evaluate", {
                "node_id": child["id"],
                "node_text": child.get("text", ""),
                "decision": verdict.get("decision"),
                "mappability": verdict.get("mappability"),
                "consistency": verdict.get("consistency"),
                "primitive_action": verdict.get("primitive_action"),
                "failure_reason": verdict.get("failure_reason"),
                "notes": verdict.get("notes", []),
            })

            decision = verdict.get("decision")

            if decision == "execute_primitive":
                primitive_action = verdict.get("primitive_action")
                child["status"] = "completed"
                self.executed_actions.append({
                    "action_index": len(self.executed_actions) + 1,
                    "source_subgoal_id": child["id"],
                    "primitive_action": primitive_action,
                })
                sibling_history.append(_history_entry(child, "completed", primitive_action=primitive_action))
                self._record("bt_action_added", {
                    "node_id": child["id"],
                    "primitive_action": primitive_action,
                })
                continue

            if decision == "decompose_more":
                child["status"] = "expanded"
                child_ok = self._solve_parent(
                    parent_node=child,
                    depth=depth + 1,
                    previous_same_level_subgoals=[],
                )
                if child_ok:
                    child["status"] = "completed"
                    sibling_history.append(_history_entry(child, "completed"))
                    continue
                child["status"] = "failed"
                sibling_history.append(_history_entry(child, "failed", note="child_failed"))
                continue

            if decision == "replan_parent":
                child["status"] = "failed"
                sibling_history.append(_history_entry(child, "failed", note=verdict.get("failure_reason")))
                self._record("replan_parent", {
                    "node_id": child["id"],
                    "failure_reason": verdict.get("failure_reason"),
                })
                continue

            child["status"] = "failed"
            sibling_history.append(_history_entry(child, "failed", note="unknown_decision"))

        parent_node["status"] = "failed"
        self._record("parent_exhausted", {"node_id": parent_node["id"]})
        return False

    def run(self) -> Dict[str, Any]:
        print("\n" + "="*60)
        print("[STEP] BT 생성 시작")
        print(f"초기 관측:\n{json.dumps(_build_observation(self.state), indent=2, ensure_ascii=False)}")
        print("="*60 + "\n")

        success = self._solve_parent(
            parent_node=self.root,
            depth=0,
            previous_same_level_subgoals=[],
        )

        print_llm_stats()

        status = "success" if success and self.executed_actions else "failed"
        print(f"\n[STEP] BT 생성 {'완료' if status == 'success' else '실패'} — 액션 {len(self.executed_actions)}개")

        return {
            "status": status,
            "algorithm": "STEP_pure_baseline",
            "task_context": self.task_context,
            "initial_root": self.root,
            "tree_nodes": list(self.tree_nodes.values()),
            "executed_actions": self.executed_actions,
            "trace": self.trace,
            "requested_goals_satisfied": success,
        }


def _resolve_task_context(args: argparse.Namespace) -> Dict[str, Any]:
    if args.task_json:
        return json.loads(args.task_json)
    return _load_json_file(args.task_file)


def _resolve_world_state(args: argparse.Namespace) -> Dict[str, Any]:
    if args.state_json:
        return json.loads(args.state_json)
    if args.state_file:
        return _load_json_file(args.state_file)
    return get_live_world_state(args.topic)


def main() -> None:
    parser = argparse.ArgumentParser(description="STEP BT Planner — BT 생성 전담")
    parser.add_argument("--task-file", type=str, default="tmp_task.json")
    parser.add_argument("--task-json", type=str, default="")
    parser.add_argument("--state-file", type=str, default="")
    parser.add_argument("--state-json", type=str, default="")
    parser.add_argument("--topic", type=str, default=DEFAULT_STATE_TOPIC)
    parser.add_argument("--max-depth", type=int, default=8)
    parser.add_argument("--max-children-per-parent", type=int, default=12)
    parser.add_argument("--max-total-iterations", type=int, default=80)
    parser.add_argument("--parallel", action="store_true", help="Parallel BT XML 생성")
    parser.add_argument("--output-json", type=str, default="result_step.json")
    parser.add_argument("--output-xml", type=str, default="step_bt.xml")
    args = parser.parse_args()

    task_context = _resolve_task_context(args)
    world_state = _resolve_world_state(args)

    planner = StepBTPlanner(
        task_context=task_context,
        world_state=world_state,
        max_depth=args.max_depth,
        max_children_per_parent=args.max_children_per_parent,
        max_total_iterations=args.max_total_iterations,
    )
    result = planner.run()

    with open(args.output_json, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print(f"\n[STEP] JSON 저장: {args.output_json}")

    if result["status"] == "success":
        if args.parallel:
            from step_bt_compiler_parallel import build_step_bt_xml as build_parallel_bt_xml
            from scheduler import schedule_plan
            schedule = schedule_plan(result)
            xml_text = build_parallel_bt_xml(result, schedule=schedule)
        else:
            xml_text = build_sequential_bt_xml(result)

        with open(args.output_xml, "w", encoding="utf-8") as f:
            f.write(xml_text)
            f.write("\n")
        print(f"[STEP] BT XML 저장: {args.output_xml}")
    else:
        print("[STEP] BT 생성 실패 — XML 저장 건너뜀")


if __name__ == "__main__":
    main()
