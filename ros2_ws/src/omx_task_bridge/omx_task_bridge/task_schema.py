import json
import re


def _extract_json_block(text: str) -> str:
    text = text.strip().replace("```json", "").replace("```", "").strip()
    match = re.search(r'\{.*\}', text, re.DOTALL)
    if not match:
        raise ValueError("No JSON object found in LLM output")
    return match.group(0)


def parse_task_json(raw_text: str) -> dict:
    json_str = _extract_json_block(raw_text)
    data = json.loads(json_str)
    validate_task_dict(data)
    return data


def validate_task_dict(data: dict) -> None:
    if "cubes" not in data:
        raise ValueError("Missing required key: cubes")

    for cube_id, task in data["cubes"].items():
        for key in ("source_zone", "goal_zone"):
            if key not in task:
                raise ValueError(f"{cube_id}: missing '{key}'")
            if not isinstance(task[key], int):
                raise ValueError(f"{cube_id}.{key} must be int")