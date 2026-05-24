from __future__ import annotations

import argparse
import ast
import json
import os
import subprocess
from typing import Any, Dict, List, Optional

from openai import OpenAI
from step_baseline_equalized import get_equalized_task_interpreter_system_prompt
SYSTEM_PROMPT = get_equalized_task_interpreter_system_prompt()

MODEL = os.getenv("RG_MODEL_TASK_INTERPRETER", "gpt-5.4")
SERVICE_TIER = os.getenv("OPENAI_SERVICE_TIER", "flex")
MAX_OUTPUT_TOKENS = int(os.getenv("RG_MAX_TASK_TOKENS", "900"))
REASONING_EFFORT = os.getenv("RG_TASK_REASONING_EFFORT", "medium")

DEFAULT_STATE_TOPIC = os.getenv("RG_STATE_TOPIC", "/state_publisher")
ROS_ECHO_TIMEOUT_SEC = float(os.getenv("RG_ROS_ECHO_TIMEOUT_SEC", "5.0"))



TASK_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "properties": {
        "task_summary": {"type": "string"},
        "goal_assignments": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "item_id": {"type": "string"},
                    "current_cell": {"type": ["string", "null"]},
                    "current_source": {
                        "type": "string",
                        "enum": ["user_command", "world_state", "unknown"]
                    },
                    "target_cell": {"type": ["string", "null"]},
                    "goal_source": {
                        "type": "string",
                        "enum": ["user_command", "world_state_goal", "unknown"]
                    },
                    "already_satisfied": {"type": "boolean"},
                },
                "required": [
                    "item_id",
                    "current_cell",
                    "current_source",
                    "target_cell",
                    "goal_source",
                    "already_satisfied",
                ],
                "additionalProperties": False,
            },
        },
        "parallel_allowed": {"type": "boolean"},
    },
    "required": ["task_summary", "goal_assignments", "parallel_allowed"],
    "additionalProperties": False,
}


def _get_client() -> OpenAI:
    api_key = os.getenv("OPENAI_API_KEY")
    if not api_key:
        raise RuntimeError("OPENAI_API_KEY is not set.")
    return OpenAI(api_key=api_key)


def _run_ros_echo(cmd: List[str], timeout_sec: float) -> str:
    completed = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout_sec,
        check=True,
    )
    return completed.stdout


def _parse_json_string_literal(raw: str) -> Dict[str, Any]:
    raw = raw.strip()

    if (raw.startswith("'") and raw.endswith("'")) or (raw.startswith('"') and raw.endswith('"')):
        try:
            decoded = ast.literal_eval(raw)
            if isinstance(decoded, str):
                return json.loads(decoded)
        except Exception:
            pass

    return json.loads(raw)


def _extract_data_block(stdout: str) -> str:
    lines = stdout.splitlines()
    collecting = False
    chunks: List[str] = []

    for line in lines:
        stripped = line.strip()

        if stripped.startswith("data:"):
            collecting = True
            after = stripped.split("data:", 1)[1].strip()
            if after:
                chunks.append(after)
            continue

        if collecting:
            if stripped == "---":
                break
            if stripped:
                chunks.append(stripped)

    if not chunks:
        raise RuntimeError(f"Could not find 'data:' block in ROS echo output:\n{stdout}")

    return " ".join(chunks).strip()


def _parse_ros_string_message(stdout: str) -> Dict[str, Any]:
    text = stdout.strip()

    try:
        return _parse_json_string_literal(text)
    except Exception:
        pass

    try:
        data_block = _extract_data_block(text)
        return _parse_json_string_literal(data_block)
    except Exception:
        pass

    start = text.find("{")
    end = text.rfind("}")
    if start != -1 and end != -1 and end > start:
        try:
            return json.loads(text[start:end + 1])
        except Exception:
            pass

    raise RuntimeError(f"Could not parse ROS topic output:\n{text}")


def _read_ros_topic_once(topic_name: str, timeout_sec: float = ROS_ECHO_TIMEOUT_SEC) -> Dict[str, Any]:
    errors: List[str] = []

    candidate_cmds = [
        ["ros2", "topic", "echo", topic_name, "--once", "--field", "data"],
        ["ros2", "topic", "echo", "--once", topic_name],
    ]

    for cmd in candidate_cmds:
        try:
            stdout = _run_ros_echo(cmd, timeout_sec)
            return _parse_ros_string_message(stdout)
        except subprocess.TimeoutExpired as exc:
            errors.append(f"TIMEOUT for command: {' '.join(cmd)} :: {exc}")
        except subprocess.CalledProcessError as exc:
            errors.append(
                f"CMD FAIL: {' '.join(cmd)}\nSTDOUT:\n{exc.stdout}\nSTDERR:\n{exc.stderr}"
            )
        except Exception as exc:
            errors.append(f"PARSE FAIL: {' '.join(cmd)} :: {exc}")

    raise RuntimeError(
        f"Failed to read topic {topic_name}.\n" + "\n\n".join(errors)
    )


def get_live_world_state(preferred_topic: str = DEFAULT_STATE_TOPIC) -> Dict[str, Any]:
    topics_to_try = [preferred_topic]
    if preferred_topic != "/state_publisher":
        topics_to_try.append("/state_publisher")
    if preferred_topic != "/box_states":
        topics_to_try.append("/box_states")

    last_error: Optional[Exception] = None
    for topic in topics_to_try:
        try:
            return _read_ros_topic_once(topic)
        except Exception as exc:
            last_error = exc
            continue

    raise RuntimeError(
        "Failed to read live robot_grid state from ROS topics. "
        "Make sure grid_action_server.py is running and ROS is sourced."
    ) from last_error


def normalize_world_state(world_state: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    if world_state is None:
        raise RuntimeError("world_state is None. Provide state or enable live topic reading.")

    state = dict(world_state)
    state.setdefault("grid_size", 3)
    state.setdefault("boxes", {})
    state.setdefault(
        "robot_holding",
        {
            "R0": "empty",
            "R1": "empty",
            "R2": "empty",
            "R3": "empty",
        },
    )
    state.setdefault("all_goals_satisfied", False)
    return state


def interpret_task(
    user_command: str,
    world_state: Optional[Dict[str, Any]] = None,
    *,
    auto_fetch_live_state: bool = True,
    preferred_topic: str = DEFAULT_STATE_TOPIC,
) -> Dict[str, Any]:
    client = _get_client()

    if world_state is None and auto_fetch_live_state:
        world_state = get_live_world_state(preferred_topic)

    normalized_state = normalize_world_state(world_state)

    payload = {
        "user_command": user_command,
        "world_state": normalized_state,
    }

    resp = client.responses.create(
        model=MODEL,
        service_tier=SERVICE_TIER,
        store=False,
        max_output_tokens=MAX_OUTPUT_TOKENS,
        reasoning={"effort": REASONING_EFFORT},
        input=[
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": json.dumps(payload, ensure_ascii=False, indent=2)},
        ],
        text={
            "format": {
                "type": "json_schema",
                "name": "robot_grid_task_interpretation",
                "schema": TASK_SCHEMA,
                "strict": True,
            }
        },
    )

    raw = resp.output_text
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        print("\n[TASK_INTERPRETER RAW OUTPUT]\n")
        print(raw)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Interpret a robot_grid user command into structured goals.")
    parser.add_argument(
        "command",
        type=str,
        nargs="?",
        default=None,
        
    )
    parser.add_argument(
        "--state-json",
        type=str,
        default="",
        help="Optional JSON string for current world state. If omitted, read from ROS topic automatically.",
    )
    parser.add_argument(
        "--topic",
        type=str,
        default=DEFAULT_STATE_TOPIC,
        help="Preferred ROS topic to read state from (default: /state_publisher)",
    )
    args = parser.parse_args()

    if args.command:
        command = args.command
    else:
        print("\n명령을 입력하세요\n>> ", end="", flush=True, file=__import__("sys").stderr)
        command = input().strip()
        if not command:
            print("명령어가 비어 있습니다.", flush=True)
            raise SystemExit(1)

    state = None
    if args.state_json:
        state = json.loads(args.state_json)

    result = interpret_task(
        command,
        state,
        auto_fetch_live_state=(state is None),
        preferred_topic=args.topic,
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
