#!/usr/bin/env python3
from __future__ import annotations

import argparse
import copy
import hashlib
import importlib
import json
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from xml.dom import minidom

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from modules.utils import set_config 

DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config_robot_grid.yaml"
set_config(str(DEFAULT_CONFIG_PATH))

from modules.utils import config
from modules.llm_provider import create_llm_provider  
from modules.base_bt_nodes import BTNodeList  
from ppa_planner.ppa_bt_constructor import (
    _format_node_list,
    _node_expr_to_str,
    _parse_node_expr,
)

BT_MODULE = importlib.import_module(config.get("scenario").get("environment") + ".bt_nodes")
LLM = create_llm_provider(config)

MAX_DEPTH = int(os.getenv("RG_RECURSIVE_MAX_DEPTH", "10"))

TRACE_PATH = Path(os.getenv("RG_RECURSIVE_TRACE_PATH", str(PROJECT_ROOT / "recursive" / "recursive_trace.jsonl")))



@dataclass
class LLMRecord:
    stage: str
    cache_key: str
    prompt: str
    response: str
    parsed: Any
    latency_sec: float


class TraceLogger:
    """
    Trace-only logger.

    Cache is intentionally removed for baseline experiments so every run makes
    fresh LLM calls and token/call counts are not distorted by reused outputs.
    """

    def __init__(self, trace_path: Path):
        self.trace_path = trace_path
        self.trace_path.parent.mkdir(parents=True, exist_ok=True)

    @staticmethod
    def key(stage: str, payload: Any) -> str:
        raw = json.dumps(payload, ensure_ascii=False, sort_keys=True)
        return f"{stage}:" + hashlib.sha256(raw.encode("utf-8")).hexdigest()[:24]

    def put(self, record: LLMRecord) -> None:
        trace_obj = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "stage": record.stage,
            "cache_key": record.cache_key,
            "latency_sec": round(record.latency_sec, 3),
            "parsed": record.parsed,
            "raw_response": record.response,
            "prompt": record.prompt if os.getenv("RG_TRACE_FULL_PROMPT", "0") == "1" else record.prompt[:3000],
        }
        with self.trace_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(trace_obj, ensure_ascii=False) + "\n")


TRACE = TraceLogger(TRACE_PATH)


def _json_dumps(obj: Any) -> str:
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"), sort_keys=True)


def _cell_sort_key(cell: Any) -> Tuple[int, int, str]:
    """Sort cells like '2,10' numerically, while keeping non-grid labels such as 'home' last."""
    m = re.fullmatch(r"\s*(-?\d+)\s*,\s*(-?\d+)\s*", str(cell))
    if not m:
        return (10**9, 10**9, str(cell))
    return (int(m.group(1)), int(m.group(2)), str(cell))


def _valid_cells_from_state(world_state: Dict[str, Any]) -> List[str]:
    cells = set()
    for rid, info in world_state.get("robots", {}).items():
        cells.update(str(c) for c in info.get("can_reach", []))
    cells.update(str(c) for c in world_state.get("reach_index", {}).keys())
    for item in world_state.get("items", {}).values():
        if item.get("at"):
            cells.add(str(item["at"]))
        if item.get("goal"):
            cells.add(str(item["goal"]))
    for c in world_state.get("robot_current_cells", {}).values():
        if c and str(c) != "home":
            cells.add(str(c))
    return sorted(cells, key=_cell_sort_key)


def _grid_context(world_state: Dict[str, Any]) -> str:
    """Return compact dynamic-grid context for prompts. No 3x3/5x5 assumptions."""
    cells = _valid_cells_from_state(world_state)
    parsed = [_cell_sort_key(c)[:2] for c in cells if _cell_sort_key(c)[0] != 10**9]
    if parsed:
        rows = sorted({r for r, _ in parsed})
        cols = sorted({c for _, c in parsed})
        grid_size = f"rows={rows[0]}..{rows[-1]} ({len(rows)} rows), cols={cols[0]}..{cols[-1]} ({len(cols)} cols), valid_cell_count={len(cells)}"
    else:
        grid_size = "unknown from state; use only listed valid cells"

    reach_index = world_state.get("reach_index") or _build_reach_index(world_state.get("robots", {}))
    handoff_cells = {c: sorted(rs) for c, rs in reach_index.items() if len(rs) >= 2}
    item_routes = {}
    for item_id, item in world_state.get("items", {}).items():
        source = item.get("at") or f"held_by:{item.get('held_by')}"
        goal = item.get("goal")
        if goal:
            source_robots = reach_index.get(str(item.get("at")), []) if item.get("at") else []
            goal_robots = reach_index.get(str(goal), [])
            item_routes[item_id] = {
                "source": source,
                "goal": goal,
                "robots_that_can_reach_source": source_robots,
                "robots_that_can_reach_goal": goal_robots,
            }

    obj = {
        "grid_is_dynamic": True,
        "grid_size_inferred_from_valid_cells": grid_size,
        "valid_cells": cells,
        "handoff_cells_shared_by_multiple_robots": handoff_cells,
        "item_route_hints_from_reach_index": item_routes,
        "important_rule": "Do not assume a 3x3 grid or any fixed grid size. Use only valid_cells and reachability from the current world_state.",
    }
    return _json_dumps(obj)


def _extract_json_object(text: str) -> Any:
    if text is None:
        raise ValueError("empty response")
    clean = re.sub(r"```(?:json)?\s*|\s*```", "", text.strip())
    try:
        return json.loads(clean)
    except json.JSONDecodeError:
        start = clean.find("{")
        end = clean.rfind("}")
        if start >= 0 and end > start:
            return json.loads(clean[start : end + 1])
        raise


def _call_llm_json(stage: str, prompt: str, key_payload: Any) -> Any:
    json_prompt = (
        prompt.strip()
        + "\n\n"
        + "Return valid json only. Do not include markdown, code fences, or explanations."
    )

    key = TRACE.key(stage, {"payload": key_payload, "prompt": json_prompt})
    print(f"\n[{stage}] LLM call: {key}")
    start = time.time()

    response = LLM.generate(json_prompt, response_format="json")

    latency = time.time() - start
    print(f"[{stage}] latency: {latency:.2f}s")
    print(f"[{stage}] raw response: {response}")

    if response is None or not str(response).strip():
        raise RuntimeError(
            f"[{stage}] LLM returned an empty response. "
            "The API call likely failed before JSON parsing. "
            "Check the API error printed above, model name, base_url, and JSON-mode support."
        )

    try:
        parsed = _extract_json_object(response)
    except Exception as exc:
        raise RuntimeError(
            f"[{stage}] Failed to parse LLM response as JSON.\n"
            f"Raw response:\n{response}"
        ) from exc

    TRACE.put(LLMRecord(stage, key, json_prompt, response, parsed, latency))
    return parsed


def _actions_desc() -> str:
    return _format_node_list(BT_MODULE.CUSTOM_ACTION_NODES)


def _conditions_desc() -> str:
    return _format_node_list(BT_MODULE.CUSTOM_CONDITION_NODES)

def normalize_world_state(raw: Dict[str, Any]) -> Dict[str, Any]:
    if not raw:
        return {}


    if "items" in raw and "robots" in raw:
        state = copy.deepcopy(raw)
        state.setdefault("reach_index", _build_reach_index(state.get("robots", {})))
        state.setdefault("robot_current_cells", {})
        return state


    state: Dict[str, Any] = {"items": {}, "robots": {}, "reach_index": {}, "robot_current_cells": {}}

    for bid, info in raw.get("boxes", {}).items():
        entry: Dict[str, Any] = {}
        held_by = info.get("held_by")
        cell = info.get("cell")
        goal = info.get("goal_cell")
        if held_by:
            entry["held_by"] = str(held_by)
        elif cell:
            entry["at"] = str(cell)
        if goal:
            entry["goal"] = str(goal)
        state["items"][str(bid)] = entry

    for rid, cells in raw.get("robot_reachable", {}).items():
        cell_list = sorted(str(c) for c in cells)
        state["robots"][str(rid)] = {"can_reach": cell_list}
        for c in cell_list:
            state["reach_index"].setdefault(c, []).append(str(rid))

    for rid, cell in raw.get("robot_at", {}).items():
        if cell:
            state["robot_current_cells"][str(rid)] = str(cell)

    for rid, item_id in raw.get("robot_holding", {}).items():
        if item_id and item_id != "empty" and item_id in state["items"]:
            state["items"][item_id].pop("at", None)
            state["items"][item_id]["held_by"] = str(rid)

    for c in state["reach_index"]:
        state["reach_index"][c] = sorted(set(state["reach_index"][c]))
    return state


def _build_reach_index(robots: Dict[str, Any]) -> Dict[str, List[str]]:
    reach_index: Dict[str, List[str]] = {}
    for rid, info in robots.items():
        for c in info.get("can_reach", []):
            reach_index.setdefault(str(c), []).append(str(rid))
    return {c: sorted(set(rs)) for c, rs in reach_index.items()}


def _read_world_from_ros_topic() -> Dict[str, Any]:
    topic = os.getenv("RG_STATE_TOPIC", "/state_publisher")
    timeout = float(os.getenv("RG_ROS_ECHO_TIMEOUT_SEC", "5.0"))
    result = subprocess.run(
        ["ros2", "topic", "echo", "--once", "--full-length", topic],
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    output = result.stdout.strip()
    m = re.search(r"data:\s*'(.+)'", output, re.DOTALL) or re.search(r"data:\s*(.+)", output, re.DOTALL)
    if not m:
        raise RuntimeError(f"ROS topic output에서 data 필드를 찾지 못함: {output[:500]}")
    data_str = m.group(1).strip()
    return normalize_world_state(json.loads(data_str))


def _load_world_state(path: Optional[str]) -> Dict[str, Any]:
    if path:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return normalize_world_state(raw)
    print("[Runner] ROS topic에서 초기 world state를 한 번 읽는 중...")
    return _read_world_from_ros_topic()


# ---------------------------------------------------------------------------
# HighLevel / MakePlan / PredictState / MakeTree prompts
# ---------------------------------------------------------------------------
HIGH_LEVEL_PROMPT = """\
You are the high-level task interpreter for a grid-world behavior-tree planner.

Given a natural-language user command and the initial world state, produce target condition nodes.
Use only condition names from AVAILABLE CONDITIONS.

### AVAILABLE CONDITIONS
{conditions}

### DYNAMIC GRID CONTEXT
{grid_context}

### INITIAL WORLD STATE
{world_json}

### USER COMMAND
{command}

### RULES
- For commands like "move all boxes/items to their goals", create one ItemAt(item_id=X, cell_id=G) goal for every item with a goal field.
- Do not invent item IDs, robot IDs, or cells.
- Do not assume a 3x3 grid. The grid size is determined only by DYNAMIC GRID CONTEXT and INITIAL WORLD STATE.
- The termination condition should usually be AllGoalsSatisfied().
- Return JSON only.

### OUTPUT SCHEMA
{{
  "goals": ["ItemAt(item_id=<item_id>, cell_id=<goal_cell>)"],
  "termination": "AllGoalsSatisfied()",
  "reason_summary": "short explanation"
}}
"""

MAKE_PLAN_PROMPT = """\
You are MakePlan in the LLM-as-BT-Planner recursive generation method.

Given the CURRENT PREDICTED WORLD STATE and ONE target condition, generate an action sequence that makes the target condition true.
The action sequence will later be passed to PredictState and MakeTree.

### AVAILABLE ACTIONS
{actions}

### AVAILABLE CONDITIONS
{conditions}

### DYNAMIC GRID CONTEXT
{grid_context}

### CURRENT PREDICTED WORLD STATE
{world_json}

### TARGET CONDITION
{goal}

### DOMAIN RULES
- Use only the available actions and exact IDs/cells from the world state and DYNAMIC GRID CONTEXT.
- Do not assume a 3x3 grid, 4x4 grid, 5x5 grid, or any fixed coordinate range. Infer all valid cells from valid_cells.
- Reach(robot_id=R, cell_id=C): robot R moves to C. R can only reach cells in robots[R].can_reach.
- Pick(robot_id=R): robot R picks an item at robot_current_cells[R].
- Place(robot_id=R): robot R places the item held by R at robot_current_cells[R].
- If the target condition is already satisfied in CURRENT PREDICTED WORLD STATE, return an empty action_sequence.
- For ItemAt(item_id=X, cell_id=G):
  1) If X is at source cell S, choose a robot that can reach S.
  2) If the same robot can also reach G, use direct pick-place.
  3) If not, use one or more handoff cells from handoff_cells_shared_by_multiple_robots.
  4) Every handoff cell H must be reachable by the robot placing at H and by the next robot picking at H.
- Prefer short valid action sequences, but validity is more important than shortest length.
- Never output a Reach to a cell not listed in that robot's can_reach.
- Do not explain outside JSON.

### OUTPUT SCHEMA
{{
  "action_sequence": ["Reach(robot_id=<robot_id>, cell_id=<valid_cell>)", "Pick(robot_id=<robot_id>)"],
  "reason_summary": "short explanation"
}}
"""

PREDICT_STATE_PROMPT = """\
You are PredictState in the LLM-as-BT-Planner recursive generation method.

Given the CURRENT PREDICTED WORLD STATE and an ACTION SEQUENCE, predict the world state after executing the whole sequence in order.
This predicted state will be reused by later MakePlan/MakeTree calls, so preserve the schema exactly.

### DYNAMIC GRID CONTEXT
{grid_context}

### CURRENT PREDICTED WORLD STATE
{world_json}

### ACTION SEQUENCE
{action_sequence_json}

### TRANSITION RULES
- Do not assume a fixed grid size. Valid cells are exactly those in DYNAMIC GRID CONTEXT / CURRENT PREDICTED WORLD STATE.
- Reach(robot_id=R, cell_id=C): set robot_current_cells[R] = C only if C is in robots[R].can_reach.
- Pick(robot_id=R): find the item whose at equals robot_current_cells[R]. Remove its at field and set held_by = R.
- Place(robot_id=R): find the item whose held_by equals R. Remove its held_by field and set at = robot_current_cells[R].
- Preserve robots, reach_index, item goals, and all unchanged fields.
- Do not invent new robots, items, cells, or fields.
- If action_sequence is empty, return the unchanged state.

### OUTPUT SCHEMA
{{
  "predicted_state": {{
    "robots": {{}},
    "items": {{}},
    "reach_index": {{}},
    "robot_current_cells": {{}}
  }},
  "reason_summary": "short explanation"
}}
"""

MAKE_TREE_PROMPT = """\
You are MakeTree in the LLM-as-BT-Planner recursive generation method.

Given ONE action and the world state immediately before the action executes, generate a unit Behavior Tree as JSON.
The unit BT must have this logic:

Fallback
  PostCondition
  Sequence
    RequiredCondition_1
    RequiredCondition_2
    Action

### AVAILABLE ACTIONS
{actions}

### AVAILABLE CONDITIONS
{conditions}

### DYNAMIC GRID CONTEXT
{grid_context}

### WORLD STATE IMMEDIATELY BEFORE ACTION
{world_json}

### ACTION
{action}

### RULES
- Generate only one unit BT for the given action.
- Do not assume a fixed grid size. Use only the cells and reachability in DYNAMIC GRID CONTEXT and WORLD STATE.
- Use exact condition/action names from AVAILABLE CONDITIONS/ACTIONS.
- Reach(robot_id=R, cell_id=C):
  post_condition = IsRobotAt(robot_id=R, cell_id=C)
  required_conditions = []
- Pick(robot_id=R):
  find C = robot_current_cells[R]
  find X where items[X].at == C
  post_condition = IsHolding(robot_id=R, item_id=X)
  required_conditions = [ItemAt(item_id=X, cell_id=C), IsRobotAt(robot_id=R, cell_id=C)]
- Place(robot_id=R):
  find C = robot_current_cells[R]
  find X where items[X].held_by == R
  post_condition = ItemAt(item_id=X, cell_id=C)
  required_conditions = [IsHolding(robot_id=R, item_id=X), IsRobotAt(robot_id=R, cell_id=C)]
- Do not use runtime-only conditions such as IsCollisionFree unless they are necessary in the action definitions.
- Do not use placeholders.
- Do not explain outside JSON.

### OUTPUT SCHEMA
{{
  "post_condition": "ItemAt(item_id=<item_id>, cell_id=<valid_cell>)",
  "required_conditions": ["IsHolding(robot_id=<robot_id>, item_id=<item_id>)", "IsRobotAt(robot_id=<robot_id>, cell_id=<valid_cell>)"],
  "action": "Place(robot_id=<robot_id>)",
  "reason_summary": "short explanation"
}}
"""


PARALLEL_COMPOSER_PROMPT = """\
You are ParallelComposer for a Behavior Tree generator.

Given multiple top-level goal subtrees, decide whether they can be executed in parallel or must remain sequential.
The code will only serialize your decision into BehaviorTree.CPP XML.
Do not invent new actions, conditions, robots, items, or cells.

### DYNAMIC GRID CONTEXT
{grid_context}

### INITIAL WORLD STATE
{world_json}

### TOP-LEVEL GOAL SUBTREES
{subtrees_json}

### DECISION RULES
- Return "Parallel" only if the top-level subtrees can run concurrently without obvious resource conflicts.
- Use "Sequence" if there is any uncertainty.
- Consider conflicts:
  1) Same robot used by multiple subtrees.
  2) Same item used by multiple subtrees.
  3) Same target cell or same handoff cell used by multiple subtrees.
  4) One subtree needs an item/cell state produced by another subtree.
  5) Two subtrees require incompatible conditions at the same time.
- Parallel is allowed when subtrees manipulate different items, use disjoint robots, and do not depend on each other.
- If only some subtrees can run in parallel, create groups.
- Each group is a list of goal_id values.
- For BehaviorTree.CPP Parallel, success_count should equal the number of parallel children that must succeed.
- Do not explain outside JSON.

### OUTPUT SCHEMA
{{
  "composition": "Sequence" or "Parallel",
  "success_count": 2,
  "groups": [["g0"], ["g1"]],
  "reason_summary": "short explanation"
}}
"""


# ---------------------------------------------------------------------------
# LLM stage wrappers
# ---------------------------------------------------------------------------
def query_high_level(command: str, world_state: Dict[str, Any]) -> Tuple[List[str], str]:
    prompt = HIGH_LEVEL_PROMPT.format(
        conditions=_conditions_desc(),
        grid_context=_grid_context(world_state),
        world_json=_json_dumps(world_state),
        command=command,
    )
    parsed = _call_llm_json("HighLevel", prompt, {"command": command, "world": world_state})
    goals = parsed.get("goals", [])
    termination = parsed.get("termination") or "AllGoalsSatisfied()"
    if not isinstance(goals, list):
        goals = []
    return [str(g) for g in goals], str(termination)


def query_make_plan(world_state: Dict[str, Any], goal: str) -> List[str]:
    prompt = MAKE_PLAN_PROMPT.format(
        actions=_actions_desc(),
        conditions=_conditions_desc(),
        grid_context=_grid_context(world_state),
        world_json=_json_dumps(world_state),
        goal=goal,
    )
    parsed = _call_llm_json("MakePlan", prompt, {"world": world_state, "goal": goal})
    seq = parsed.get("action_sequence", [])
    return [str(a) for a in seq] if isinstance(seq, list) else []


def query_predict_state(world_state: Dict[str, Any], action_sequence: List[str]) -> Dict[str, Any]:
    if not action_sequence:
        return copy.deepcopy(world_state)
    prompt = PREDICT_STATE_PROMPT.format(
        grid_context=_grid_context(world_state),
        world_json=_json_dumps(world_state),
        action_sequence_json=_json_dumps(action_sequence),
    )
    parsed = _call_llm_json("PredictState", prompt, {"world": world_state, "actions": action_sequence})
    predicted = parsed.get("predicted_state", parsed)
    return normalize_world_state(predicted)


def query_make_tree(action: str, world_before_action: Dict[str, Any]) -> Dict[str, Any]:
    prompt = MAKE_TREE_PROMPT.format(
        actions=_actions_desc(),
        conditions=_conditions_desc(),
        grid_context=_grid_context(world_before_action),
        world_json=_json_dumps(world_before_action),
        action=action,
    )
    parsed = _call_llm_json("MakeTree", prompt, {"world": world_before_action, "action": action})
    # field name 통일만 수행. 의미 보정은 하지 않음.
    if "pre_conditions" in parsed and "required_conditions" not in parsed:
        parsed["required_conditions"] = parsed.get("pre_conditions", [])
    parsed.setdefault("required_conditions", [])
    parsed.setdefault("action", action)
    return parsed


# ---------------------------------------------------------------------------
# LLM-guided parallel composition
# ---------------------------------------------------------------------------
def _extract_exprs_from_unit(unit: Dict[str, Any]) -> List[str]:
    exprs: List[str] = []
    if unit.get("post_condition"):
        exprs.append(str(unit["post_condition"]))
    for cond in unit.get("required_conditions", []):
        if str(cond).strip():
            exprs.append(str(cond))
    if unit.get("action"):
        exprs.append(str(unit["action"]))
    return exprs


def _summarize_goal_subtree(goal_id: str, goal: str, units: List[Dict[str, Any]]) -> Dict[str, Any]:
    """Summarize one top-level goal subtree for ParallelComposer."""
    robots, items, cells = set(), set(), set()
    actions: List[str] = []
    conditions: List[str] = []

    for unit in units:
        for expr in _extract_exprs_from_unit(unit):
            try:
                name, params = _parse_node_expr(expr)
            except Exception:
                continue

            if name in BTNodeList.ACTION_NODES:
                actions.append(expr)
            elif name in BTNodeList.CONDITION_NODES:
                conditions.append(expr)

            if "robot_id" in params:
                robots.add(str(params["robot_id"]))
            if "item_id" in params:
                items.add(str(params["item_id"]))
            if "cell_id" in params:
                cells.add(str(params["cell_id"]))

    return {
        "goal_id": goal_id,
        "goal": goal,
        "robots_used": sorted(robots),
        "items_used": sorted(items),
        "cells_used": sorted(cells, key=_cell_sort_key),
        "actions": actions,
        "conditions": conditions,
        "num_units": len(units),
        "units": units,
    }


def query_parallel_composer(initial_state: Dict[str, Any], goal_subtrees: List[Dict[str, Any]]) -> Dict[str, Any]:
    """Ask LLM whether top-level goal subtrees should be Sequence or Parallel."""
    if len(goal_subtrees) <= 1:
        return {
            "composition": "Sequence",
            "success_count": 1,
            "groups": [[goal_subtrees[0]["goal_id"]]] if goal_subtrees else [],
            "reason_summary": "Only one top-level subtree.",
        }

    prompt = PARALLEL_COMPOSER_PROMPT.format(
        grid_context=_grid_context(initial_state),
        world_json=_json_dumps(initial_state),
        subtrees_json=_json_dumps(goal_subtrees),
    )
    parsed = _call_llm_json(
        "ParallelComposer",
        prompt,
        {"world": initial_state, "goal_subtrees": goal_subtrees},
    )

    composition = str(parsed.get("composition", "Sequence")).strip()
    if composition not in {"Sequence", "Parallel"}:
        composition = "Sequence"

    valid_goal_ids = {g["goal_id"] for g in goal_subtrees}
    groups_raw = parsed.get("groups", [])
    groups: List[List[str]] = []
    if isinstance(groups_raw, list):
        for group in groups_raw:
            if isinstance(group, list):
                filtered = [str(gid) for gid in group if str(gid) in valid_goal_ids]
                if filtered:
                    groups.append(filtered)
            elif str(group) in valid_goal_ids:
                groups.append([str(group)])

    used = {gid for group in groups for gid in group}
    for gid in sorted(valid_goal_ids):
        if gid not in used:
            groups.append([gid])

    if not groups:
        groups = [[g["goal_id"]] for g in goal_subtrees]
        composition = "Sequence"

    try:
        success_count = int(parsed.get("success_count", len(groups)))
    except Exception:
        success_count = len(groups)

    if composition == "Sequence":
        success_count = len(groups)
    else:
        success_count = max(1, min(success_count, len(groups)))

    return {
        "composition": composition,
        "success_count": success_count,
        "groups": groups,
        "reason_summary": str(parsed.get("reason_summary", "")),
    }


# ---------------------------------------------------------------------------
# Recursive expansion
# ---------------------------------------------------------------------------

def expand_behavior_tree(
    node_list: List[str],
    state: Dict[str, Any],
    depth: int = 0,
    visiting: Optional[List[str]] = None,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Return (unit_bt_list, predicted_state_after_node_list)."""
    if visiting is None:
        visiting = []
    if depth > MAX_DEPTH:
        print(f"[Expand] max depth reached: depth={depth}")
        return [], state

    units: List[Dict[str, Any]] = []
    current_state = copy.deepcopy(state)

    for goal in node_list:
        goal = str(goal)
        indent = "  " * depth
        print(f"\n{indent}[Expand] depth={depth}, goal={goal}")

        if goal in visiting:
            print(f"{indent}[Expand] cycle detected. Skip recursive goal: {goal}")
            continue

        action_sequence = query_make_plan(current_state, goal)
        print(f"{indent}[Expand] plan={action_sequence}")

        if not action_sequence:
            print(f"{indent}[Expand] already satisfied or no plan: {goal}")
            continue

        next_state = query_predict_state(current_state, action_sequence)
        pre_last_state = query_predict_state(current_state, action_sequence[:-1])
        last_action = action_sequence[-1]

        unit = query_make_tree(last_action, pre_last_state)
        print(f"{indent}[Expand] unit={unit}")

        child_goals = [str(c) for c in unit.get("required_conditions", []) if str(c).strip()]
        child_units, _ = expand_behavior_tree(
            child_goals,
            current_state,
            depth=depth + 1,
            visiting=visiting + [goal],
        )

        units.extend(child_units)
        units.append(unit)
        current_state = next_state

    return units, current_state


# ---------------------------------------------------------------------------
# XML generation
# ---------------------------------------------------------------------------
def _expr_to_elem(expr: str) -> ET.Element:
    name, params = _parse_node_expr(expr)
    elem = ET.Element(name)
    for k, v in sorted(params.items()):
        elem.set(str(k), str(v))
    return elem


def _unit_to_xml(unit: Dict[str, Any]) -> ET.Element:
    post_condition = unit.get("post_condition")
    action = unit.get("action")
    required = unit.get("required_conditions", [])

    if not post_condition or not action:
        raise ValueError(f"invalid unit BT: {unit}")

    fb = ET.Element("Fallback")
    fb.append(_expr_to_elem(str(post_condition)))

    seq = ET.Element("Sequence")
    for cond in required:
        seq.append(_expr_to_elem(str(cond)))
    seq.append(_expr_to_elem(str(action)))
    fb.append(seq)
    return fb


def build_xml(units: List[Dict[str, Any]], termination: str = "AllGoalsSatisfied()") -> str:
    root = ET.Element("root", {"BTCPP_format": "4"})
    bt = ET.SubElement(root, "BehaviorTree", {"ID": "main_tree"})

    outer_fb = ET.SubElement(bt, "Fallback")
    outer_fb.append(_expr_to_elem(termination))

    seq = ET.SubElement(outer_fb, "Sequence")
    for unit in units:
        seq.append(_unit_to_xml(unit))

    action_nodes, condition_nodes = set(), set()
    for unit in units:
        exprs = [unit.get("action", ""), unit.get("post_condition", "")] + list(unit.get("required_conditions", []))
        for expr in exprs:
            if not expr:
                continue
            name, _ = _parse_node_expr(str(expr))
            if name in BTNodeList.ACTION_NODES:
                action_nodes.add(name)
            elif name in BTNodeList.CONDITION_NODES:
                condition_nodes.add(name)
    term_name, _ = _parse_node_expr(termination)
    condition_nodes.add(term_name)

    model = ET.SubElement(root, "TreeNodesModel")
    for name in sorted(action_nodes):
        ET.SubElement(model, "Action", {"ID": name})
    for name in sorted(condition_nodes):
        ET.SubElement(model, "Condition", {"ID": name, "editable": "true"})

    xml_bytes = ET.tostring(root, encoding="UTF-8")
    return minidom.parseString(xml_bytes).toprettyxml(indent="  ", newl="\n")


def build_xml_with_composition(
    goal_subtrees: List[Dict[str, Any]],
    composition_decision: Dict[str, Any],
    termination: str = "AllGoalsSatisfied()",
) -> str:
    """Serialize goal subtrees using LLM's Sequence/Parallel decision."""
    root = ET.Element("root", {"BTCPP_format": "4"})
    bt = ET.SubElement(root, "BehaviorTree", {"ID": "main_tree"})

    outer_fb = ET.SubElement(bt, "Fallback")
    outer_fb.append(_expr_to_elem(termination))

    subtree_by_id = {g["goal_id"]: g for g in goal_subtrees}
    composition = str(composition_decision.get("composition", "Sequence"))
    groups = composition_decision.get("groups") or [[g["goal_id"]] for g in goal_subtrees]

    if composition == "Parallel" and len(groups) >= 2:
        par = ET.SubElement(
            outer_fb,
            "Parallel",
            {"success_count": str(composition_decision.get("success_count", len(groups)))},
        )
        for group in groups:
            group_seq = ET.SubElement(par, "Sequence")
            for gid in group:
                subtree = subtree_by_id.get(str(gid))
                if not subtree:
                    continue
                for unit in subtree.get("units", []):
                    group_seq.append(_unit_to_xml(unit))
    else:
        seq = ET.SubElement(outer_fb, "Sequence")
        for group in groups:
            for gid in group:
                subtree = subtree_by_id.get(str(gid))
                if not subtree:
                    continue
                for unit in subtree.get("units", []):
                    seq.append(_unit_to_xml(unit))

    all_units: List[Dict[str, Any]] = []
    for subtree in goal_subtrees:
        all_units.extend(subtree.get("units", []))

    action_nodes, condition_nodes = set(), set()
    for unit in all_units:
        exprs = [unit.get("action", ""), unit.get("post_condition", "")] + list(unit.get("required_conditions", []))
        for expr in exprs:
            if not expr:
                continue
            name, _ = _parse_node_expr(str(expr))
            if name in BTNodeList.ACTION_NODES:
                action_nodes.add(name)
            elif name in BTNodeList.CONDITION_NODES:
                condition_nodes.add(name)
    term_name, _ = _parse_node_expr(termination)
    condition_nodes.add(term_name)

    model = ET.SubElement(root, "TreeNodesModel")
    for name in sorted(action_nodes):
        ET.SubElement(model, "Action", {"ID": name})
    for name in sorted(condition_nodes):
        ET.SubElement(model, "Condition", {"ID": name, "editable": "true"})

    xml_bytes = ET.tostring(root, encoding="UTF-8")
    return minidom.parseString(xml_bytes).toprettyxml(indent="  ", newl="\n")


# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
def save_run_log(
    output_xml: Path,
    command: str,
    initial_state: Dict[str, Any],
    final_predicted_state: Dict[str, Any],
    goals: List[str],
    termination: str,
    units: List[Dict[str, Any]],
    duration_sec: float,
    composition_decision: Optional[Dict[str, Any]] = None,
    goal_subtrees: Optional[List[Dict[str, Any]]] = None,
) -> Path:
    log = {
        "method": "LLM-as-BT-Planner recursive baseline",
        "child_state_policy": "current_pre_action_state",
        "model": getattr(LLM, "model_name", "unknown"),
        "command": command,
        "goals": goals,
        "termination": termination,
        "num_units": len(units),
        "duration_sec": round(duration_sec, 3),
        "llm_calls": getattr(LLM, "call_count", None),
        "prompt_tokens": getattr(LLM, "total_prompt_tokens", None),
        "completion_tokens": getattr(LLM, "total_completion_tokens", None),
        "total_tokens": getattr(LLM, "total_tokens", None),
        "initial_state": initial_state,
        "final_predicted_state": final_predicted_state,
        "units": units,
        "composition_decision": composition_decision,
        "goal_subtrees": goal_subtrees,
        "output_xml": str(output_xml),
        "trace_path": str(TRACE_PATH),
        "cache_enabled": False,
    }
    log_path = output_xml.with_suffix(".run_log.json")
    log_path.write_text(json.dumps(log, ensure_ascii=False, indent=2), encoding="utf-8")
    return log_path


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main() -> None:
    parser = argparse.ArgumentParser(description="LLM-as-BT-Planner recursive baseline generator")
    parser.add_argument("--command", required=True, help="자연어 명령")
    parser.add_argument(
        "--output-xml",
        default=str(PROJECT_ROOT / "scenarios" / "robot_grid" / "recursive_bt.xml"),
        help="출력 XML 경로. 기본값은 main.py가 바로 읽는 scenarios/robot_grid/recursive_bt.xml",
    )
    parser.add_argument("--world-json", default=None, help="초기 world state JSON 파일. 없으면 /state_publisher를 한 번 읽음")
    args = parser.parse_args()

    t0 = time.time()
    initial_state = _load_world_state(args.world_json)
    if not initial_state:
        raise RuntimeError("initial world state를 읽지 못했습니다.")

    print("\n[Runner] initial world state")
    print(_json_dumps(initial_state))
    print("\n[Runner] dynamic grid context")
    print(_grid_context(initial_state))
    print("[Runner] child_state_policy=current_pre_action_state")

    goals, termination = query_high_level(args.command, initial_state)
    print(f"\n[Runner] goals={goals}")
    print(f"[Runner] termination={termination}")
    if not goals:
        raise RuntimeError("HighLevel이 goal을 생성하지 못했습니다.")

    goal_subtrees: List[Dict[str, Any]] = []
    all_units: List[Dict[str, Any]] = []
    current_world = copy.deepcopy(initial_state)

    for idx, goal in enumerate(goals):
        print(f"\n[Runner] ===== top-level goal: {goal} =====")
        units, current_world = expand_behavior_tree([goal], current_world, depth=0)
        goal_id = f"g{idx}"
        goal_subtree = _summarize_goal_subtree(goal_id, goal, units)
        goal_subtrees.append(goal_subtree)
        all_units.extend(units)

    if not all_units:
        raise RuntimeError("생성된 unit BT가 없습니다.")

    composition_decision = query_parallel_composer(initial_state, goal_subtrees)
    print("\n[Runner] composition decision")
    print(_json_dumps(composition_decision))

    output_xml = Path(args.output_xml)
    if not output_xml.is_absolute():
        output_xml = PROJECT_ROOT / output_xml
    output_xml.parent.mkdir(parents=True, exist_ok=True)
    output_xml.write_text(
        build_xml_with_composition(goal_subtrees, composition_decision, termination),
        encoding="utf-8",
    )

    duration = time.time() - t0
    log_path = save_run_log(
        output_xml,
        args.command,
        initial_state,
        current_world,
        goals,
        termination,
        all_units,
        duration,
        composition_decision=composition_decision,
        goal_subtrees=goal_subtrees,
    )

    print(f"\n[Runner] BT XML saved: {output_xml}")
    print(f"[Runner] run log saved: {log_path}")
    print(f"[Runner] trace saved: {TRACE_PATH}")
    LLM.print_stats()


if __name__ == "__main__":
    main()
