from __future__ import annotations

import argparse
import json
import os
from typing import Any, Dict, List

from step_common import DEFAULT_STEP_MODEL, call_structured_model
from step_baseline_equalized import get_equalized_terminator_prompt

DEVELOPER_PROMPT = get_equalized_terminator_prompt()

MODEL = os.getenv("RG_STEP_MODEL_LEAF", DEFAULT_STEP_MODEL)
MAX_OUTPUT_TOKENS = int(os.getenv("RG_STEP_LEAF_MAX_TOKENS", "900"))
REASONING_EFFORT = os.getenv("RG_STEP_LEAF_REASONING_EFFORT", os.getenv("RG_STEP_REASONING_EFFORT", "low"))


LEAF_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "mappability": {"type": "boolean"},
        "consistency": {"type": "boolean"},
        "decision": {
            "type": "string",
            "enum": ["execute_primitive", "decompose_more", "replan_parent"],
        },
        "primitive_action": {
            "type": ["object", "null"],
            "properties": {
                "name": {"type": "string", "enum": ["Reach", "Pick", "Place"]},
                "robot_id": {"type": ["string", "null"]},
                "item_id": {"type": ["string", "null"]},
                "cell_id": {"type": ["string", "null"]},
            },
            "required": ["name", "robot_id", "item_id", "cell_id"],
            "additionalProperties": False,
        },
        "failure_reason": {"type": ["string", "null"]},
        "notes": {"type": "array", "items": {"type": "string"}},
    },
    "required": ["mappability", "consistency", "decision", "primitive_action", "failure_reason", "notes"],
    "additionalProperties": False,
}


def evaluate_leaf_node(
    *,
    current_subgoal: Dict[str, Any],
    parent_node: Dict[str, Any],
    previous_same_level_subgoals: List[Dict[str, Any]],
    observation: Dict[str, Any],   # items + robots(can_reach)
    primitives: Dict[str, Any],    # actions + rules (코드 계산값 없음)
    task_context: Dict[str, Any],
) -> Dict[str, Any]:
    payload = {
        "task_context": task_context,
        "parent_node": parent_node,
        "current_subgoal": current_subgoal,
        "previous_same_level_subgoals": previous_same_level_subgoals,
        "observation": observation,
        "primitives": primitives,
    }
    return call_structured_model(
        model=MODEL,
        developer_prompt=DEVELOPER_PROMPT,
        payload=payload,
        schema_name="robot_grid_step_leaf_terminate",
        schema=LEAF_SCHEMA,
        max_output_tokens=MAX_OUTPUT_TOKENS,
        reasoning_effort=REASONING_EFFORT,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--subgoal-json", type=str, required=True)
    parser.add_argument("--parent-json", type=str, required=True)
    parser.add_argument("--siblings-json", type=str, default="[]")
    parser.add_argument("--observation-json", type=str, required=True)
    parser.add_argument("--primitives-json", type=str, required=True)
    parser.add_argument("--task-json", type=str, required=True)
    args = parser.parse_args()

    result = evaluate_leaf_node(
        current_subgoal=json.loads(args.subgoal_json),
        parent_node=json.loads(args.parent_json),
        previous_same_level_subgoals=json.loads(args.siblings_json),
        observation=json.loads(args.observation_json),
        primitives=json.loads(args.primitives_json),
        task_context=json.loads(args.task_json),
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
