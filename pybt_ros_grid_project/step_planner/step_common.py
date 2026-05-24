from __future__ import annotations

import ast
import json
import os
import subprocess
from typing import Any, Dict, List, Optional

try:
    from openai import OpenAI  # type: ignore
except Exception:
    OpenAI = None  # type: ignore


DEFAULT_SERVICE_TIER = os.getenv("OPENAI_SERVICE_TIER", "flex")
DEFAULT_REASONING_EFFORT = os.getenv("RG_STEP_REASONING_EFFORT", "low")
# DEFAULT_STEP_MODEL = os.getenv("RG_STEP_MODEL", "gpt-5.4")
DEFAULT_STEP_MODEL = os.getenv("RG_STEP_MODEL", "o4-mini")
DEFAULT_STATE_TOPIC = os.getenv("RG_STATE_TOPIC", "/state_publisher")
ROS_ECHO_TIMEOUT_SEC = float(os.getenv("RG_ROS_ECHO_TIMEOUT_SEC", "5.0"))

_REASONING_MODEL_PREFIXES = ("o1", "o3", "o4", "gpt-5")

# ── LLM 호출 통계 ─────────────────────────────────────────────────────────────
_llm_stats: Dict[str, Any] = {
    "call_count": 0,
    "total_input_tokens": 0,
    "total_output_tokens": 0,
    "total_tokens": 0,
}


def get_llm_stats() -> Dict[str, Any]:
    return dict(_llm_stats)


def print_llm_stats() -> None:
    s = _llm_stats
    calls = s["call_count"]
    avg_input  = s["total_input_tokens"]  / calls if calls else 0
    avg_output = s["total_output_tokens"] / calls if calls else 0
    avg_total  = s["total_tokens"]        / calls if calls else 0
    print("\n" + "="*60)
    print("[LLM 통계]")
    print(f"  총 호출 횟수       : {calls}")
    print(f"  총 input  tokens   : {s['total_input_tokens']}")
    print(f"  총 output tokens   : {s['total_output_tokens']}")
    print(f"  총 tokens          : {s['total_tokens']}")
    print(f"  평균 input  tokens : {avg_input:.1f}")
    print(f"  평균 output tokens : {avg_output:.1f}")
    print(f"  평균 tokens        : {avg_total:.1f}")
    print("="*60 + "\n")
# ─────────────────────────────────────────────────────────────────────────────


def _is_reasoning_model(model: str) -> bool:
    return any(model.startswith(p) for p in _REASONING_MODEL_PREFIXES)


def get_client() -> "OpenAI":
    if OpenAI is None:
        raise RuntimeError("openai package is not installed.")
    api_key = os.getenv("OPENAI_API_KEY")
    if not api_key:
        raise RuntimeError("OPENAI_API_KEY is not set.")
    return OpenAI(api_key=api_key)


def call_structured_model(
    *,
    model: str,
    developer_prompt: str,
    payload: Dict[str, Any],
    schema_name: str,
    schema: Dict[str, Any],
    max_output_tokens: int,
    reasoning_effort: Optional[str] = None,
    service_tier: Optional[str] = None,
) -> Dict[str, Any]:
    client = get_client()
    kwargs: Dict[str, Any] = dict(
        model=model,
        store=False,
        service_tier=service_tier or DEFAULT_SERVICE_TIER,
        max_output_tokens=max_output_tokens,
        input=[
            {"role": "developer", "content": developer_prompt},
            {"role": "user", "content": json.dumps(payload, ensure_ascii=False, indent=2)},
        ],
        text={"format": {"type": "json_schema", "name": schema_name, "schema": schema, "strict": True}},
    )
    if _is_reasoning_model(model):
        kwargs["reasoning"] = {"effort": reasoning_effort or DEFAULT_REASONING_EFFORT}

    resp = client.responses.create(**kwargs)

    # 통계 누적
    _llm_stats["call_count"] += 1
    usage = getattr(resp, "usage", None)
    if usage:
        inp  = getattr(usage, "input_tokens",  0) or 0
        out  = getattr(usage, "output_tokens", 0) or 0
        _llm_stats["total_input_tokens"]  += inp
        _llm_stats["total_output_tokens"] += out
        _llm_stats["total_tokens"]        += inp + out
        print(f"[LLM] 호출 #{_llm_stats['call_count']} — "
              f"input={inp} / output={out} / 누적={_llm_stats['total_tokens']} tokens")

    return json.loads(resp.output_text)


def _run_ros_echo(cmd: List[str], timeout_sec: float) -> str:
    completed = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_sec, check=True)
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
        raise RuntimeError(f"Could not find 'data:' block:\n{stdout}")
    return " ".join(chunks).strip()


def _parse_ros_string_message(stdout: str) -> Dict[str, Any]:
    text = stdout.strip()
    for fn in [_parse_json_string_literal,
               lambda t: _parse_json_string_literal(_extract_data_block(t))]:
        try:
            return fn(text)
        except Exception:
            pass
    start, end = text.find("{"), text.rfind("}")
    if start != -1 and end > start:
        try:
            return json.loads(text[start:end + 1])
        except Exception:
            pass
    raise RuntimeError(f"Could not parse ROS topic output:\n{text}")


def _read_ros_topic_once(topic_name: str, timeout_sec: float = ROS_ECHO_TIMEOUT_SEC) -> Dict[str, Any]:
    errors: List[str] = []
    for cmd in [
        ["ros2", "topic", "echo", topic_name, "--once", "--field", "data"],
        ["ros2", "topic", "echo", "--once", topic_name],
    ]:
        try:
            return _parse_ros_string_message(_run_ros_echo(cmd, timeout_sec))
        except Exception as exc:
            errors.append(f"{' '.join(cmd)}: {exc}")
    raise RuntimeError(f"Failed to read topic {topic_name}.\n" + "\n".join(errors))


def get_live_world_state(preferred_topic: str = DEFAULT_STATE_TOPIC) -> Dict[str, Any]:
    topics = [preferred_topic]
    if preferred_topic != "/state_publisher":
        topics.append("/state_publisher")
    if preferred_topic != "/box_states":
        topics.append("/box_states")
    last_error: Optional[Exception] = None
    for topic in topics:
        try:
            return _read_ros_topic_once(topic)
        except Exception as exc:
            last_error = exc
    raise RuntimeError("Failed to read live robot_grid state from ROS.") from last_error


def normalize_world_state(world_state: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    if world_state is None:
        raise RuntimeError("world_state is None.")
    state = dict(world_state)
    state.setdefault("grid_size", 3)
    state.setdefault("boxes", {})
    state.setdefault("robot_holding", {})
    state.setdefault("all_goals_satisfied", False)
    return state


__all__ = [
    "DEFAULT_SERVICE_TIER", "DEFAULT_REASONING_EFFORT", "DEFAULT_STEP_MODEL",
    "DEFAULT_STATE_TOPIC", "ROS_ECHO_TIMEOUT_SEC",
    "get_client", "call_structured_model", "get_live_world_state", "normalize_world_state",
    "get_llm_stats", "print_llm_stats",
]
