from __future__ import annotations

import argparse
import json
import os
from typing import Any, Dict, List

from step_common import DEFAULT_STEP_MODEL, call_structured_model
from step_baseline_equalized import get_equalized_decomposer_prompt

DEVELOPER_PROMPT = get_equalized_decomposer_prompt()

MODEL = os.getenv("RG_STEP_MODEL_DECOMPOSE", DEFAULT_STEP_MODEL)
MAX_OUTPUT_TOKENS = int(os.getenv("RG_STEP_DECOMPOSE_MAX_TOKENS", "3000"))
REASONING_EFFORT = os.getenv("RG_STEP_DECOMPOSE_REASONING_EFFORT", os.getenv("RG_STEP_REASONING_EFFORT", "low"))


SUBGOAL_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "done_with_parent": {"type": "boolean"},
        "next_subgoal": {
            "type": ["object", "null"],
            "properties": {
                "id": {"type": "string"},
                "parent_id": {"type": "string"},
                "text": {"type": "string"},
                "subgoal_type": {
                    "type": "string",
                    "enum": ["transport_object", "primitive_reach", "primitive_pick", "primitive_place"],
                },
                "item_id": {"type": ["string", "null"]},
                "robot_id": {"type": ["string", "null"]},
                "source_cell": {"type": ["string", "null"]},
                "target_cell": {"type": ["string", "null"]},
                "cell_id": {"type": ["string", "null"]},
            },
            "required": ["id", "parent_id", "text", "subgoal_type",
                         "item_id", "robot_id", "source_cell", "target_cell", "cell_id"],
            "additionalProperties": False,
        },
        "notes": {"type": "array", "items": {"type": "string"}},
    },
    "required": ["done_with_parent", "next_subgoal", "notes"],
    "additionalProperties": False,
}


def propose_next_subgoal(
    *,
    parent_node: Dict[str, Any],
    previous_same_level_subgoals: List[Dict[str, Any]],
    observation: Dict[str, Any],   # items + robots(can_reach)
    task_context: Dict[str, Any],
    primitives: Dict[str, Any],    # actions + rules (코드 계산값 없음)
) -> Dict[str, Any]:
    payload = {
        "task_context": task_context,
        "parent_node": parent_node,
        "previous_same_level_subgoals": previous_same_level_subgoals,
        "observation": observation,
        "primitives": primitives,
    }
    return call_structured_model(
        model=MODEL,
        developer_prompt=DEVELOPER_PROMPT,
        payload=payload,
        schema_name="robot_grid_step_subgoal_decompose",
        schema=SUBGOAL_SCHEMA,
        max_output_tokens=MAX_OUTPUT_TOKENS,
        reasoning_effort=REASONING_EFFORT,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--parent-json", type=str, required=True)
    parser.add_argument("--siblings-json", type=str, default="[]")
    parser.add_argument("--observation-json", type=str, required=True)
    parser.add_argument("--task-json", type=str, required=True)
    parser.add_argument("--primitives-json", type=str, required=True)
    args = parser.parse_args()

    result = propose_next_subgoal(
        parent_node=json.loads(args.parent_json),
        previous_same_level_subgoals=json.loads(args.siblings_json),
        observation=json.loads(args.observation_json),
        task_context=json.loads(args.task_json),
        primitives=json.loads(args.primitives_json),
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
