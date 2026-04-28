import requests

OLLAMA_URL = "http://localhost:11434/api/generate"
MODEL_NAME = "qwen2.5-coder:7b"


def build_prompt(user_command: str) -> str:
    return f"""You are a robot task parser.

Convert the following natural language command into JSON only.
Do not explain anything.
Do not write markdown.
Output exactly one JSON object.

The user may specify one or more cubes.
Each cube has a source zone and a goal zone.
Zones are integers from 1 to 16.
Cube IDs are C1, C2, C3, ...

Output format:
{{
  "cubes": {{
    "C1": {{"source_zone": <int>, "goal_zone": <int>}},
    "C2": {{"source_zone": <int>, "goal_zone": <int>}}
  }}
}}

Only include cubes that are mentioned in the command.

User command:
"{user_command}"
""".strip()


def query_ollama(user_command: str) -> str:
    prompt = build_prompt(user_command)
    response = requests.post(
        OLLAMA_URL,
        json={"model": MODEL_NAME, "prompt": prompt, "stream": False},
        timeout=60,
    )
    response.raise_for_status()
    data = response.json()
    if "response" not in data:
        raise ValueError("Ollama response missing 'response' field")
    return data["response"]