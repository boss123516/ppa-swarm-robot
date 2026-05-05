"""
nl_parser.py
자연어 명령을 받아 ollama(qwen2.5-coder:7b)로 TaskSpec JSON을 생성하는 모듈.
"""

import json
import re
import requests

OLLAMA_URL = "http://localhost:11434/api/generate"
MODEL_NAME = "qwen2.5-coder:7b"


def _build_prompt(user_command: str) -> str:
    return f"""You are a robot task parser.

Convert the following natural language command into JSON only.
Do not explain anything.
Do not write markdown.
Output exactly one JSON object.

Output format:
{{
  "cubes": {{
    "C1": {{"from_zone": <int>, "to_zone": <int>}},
    "C2": {{"from_zone": <int>, "to_zone": <int>}}
  }}
}}

Rules:
- Only include cubes that are mentioned in the command.
- Zones are integers from 1 to 16.
- Cube IDs are C1, C2, C3, ...

User command:
"{user_command}"
""".strip()


def _strip_and_extract_json(text: str) -> str:
    """
    LLM 출력에서 JSON 블록만 추출하는 함수.
    코드펜스, 설명 텍스트 등을 제거함.
    """
    text = text.strip()
    text = re.sub(r"```json|```", "", text).strip()
    match = re.search(r'\{.*\}', text, re.DOTALL)
    if not match:
        raise ValueError(f"JSON 블록을 찾을 수 없음. LLM 출력:\n{text}")
    return match.group(0)


def _validate_task_spec(data: dict) -> None:
    """
    파싱된 TaskSpec의 유효성 검증 함수.
    cubes 키가 있고, 각 cube에 from_zone/to_zone이 int인지 확인.
    """
    if "cubes" not in data:
        raise ValueError("TaskSpec에 'cubes' 키가 없음")
    for cube_id, task in data["cubes"].items():
        for key in ("from_zone", "to_zone"):
            if key not in task:
                raise ValueError(f"{cube_id}에 '{key}' 키가 없음")
            if not isinstance(task[key], int):
                raise ValueError(f"{cube_id}.{key}는 int여야 함")


def parse_nl_command(user_command: str) -> dict:
    """
    자연어 명령을 받아 TaskSpec dict를 반환하는 메인 함수.
    ollama 호출 → JSON 추출 → 검증 순서로 처리.
    """
    prompt = _build_prompt(user_command)

    response = requests.post(
        OLLAMA_URL,
        json={
            "model": MODEL_NAME,
            "prompt": prompt,
            "stream": False,
        },
        timeout=60,
    )
    response.raise_for_status()

    data = response.json()
    if "response" not in data:
        raise ValueError("ollama 응답에 'response' 필드가 없음")

    raw_text = data["response"]
    json_str = _strip_and_extract_json(raw_text)
    task_spec = json.loads(json_str)
    _validate_task_spec(task_spec)

    return task_spec