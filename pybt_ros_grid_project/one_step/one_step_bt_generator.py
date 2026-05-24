"""
One-Step BT Generator — Robot Grid Scenario
---------------------------------------------
논문 "LLM-as-BT-Planner" (ICRA 2025) Scheme 1 구조를 따릅니다.
프롬프트는 모듈화된 txt 파일로 관리하며, 조립 구조는 논문과 동일합니다.

프롬프트 구조 (논문 end_to_end_v3 방식):
  system + task + domain + behaviortree + output_format + example + template

출력: JSON { thought, action_sequence, behavior_tree(XML) }
      → behavior_tree 필드를 input_bt.xml로 저장

Goal 해석:
  - 좌표 명시 명령: "purple을 (1,2)로" → regex 파싱
  - 자연어 명령: "서로 바꿔줘", "purple만 옮겨줘" → LLM이 goal 해석

Usage:
    python3 one_step/one_step_bt_generator.py --random
    python3 one_step/one_step_bt_generator.py --task "Move purple to (1,2)"
    python3 one_step/one_step_bt_generator.py --config config_robot_grid.yaml
"""

import os
import sys
import re
import json
import argparse
import random
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from modules.llm_provider import create_llm_provider, LLMProvider
from modules.utils import load_config

# ─────────────────────────────────────────────
# 경로 설정
# ─────────────────────────────────────────────
PROJECT_ROOT  = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCENARIO_DIR  = os.path.join(PROJECT_ROOT, "scenarios", "robot_grid")
PROMPT_DIR    = os.path.join(PROJECT_ROOT, "one_step", "prompts", "one_step")
OUTPUT_XML    = os.path.join(SCENARIO_DIR, "input_bt.xml")
SCENE_JSON    = os.path.join(SCENARIO_DIR, "scene.json")


# ─────────────────────────────────────────────
# 프롬프트 파일 로더 (논문과 동일한 모듈화 구조)
# ─────────────────────────────────────────────
def load_prompt(filename: str) -> str:
    path = os.path.join(PROMPT_DIR, filename)
    with open(path, "r", encoding="utf-8") as f:
        return f.read().strip()


def build_domain_text(grid_size: int) -> str:
    """grid_size에 맞게 domain 섹션을 동적으로 생성 (world.py와 동일한 robot 배치 로직).
    NxN 그리드 → (N-1)² 로봇, 각 내부 vertex에 1개씩 배치."""

    def reachable_cells(vx, vy):
        candidates = [(vy - 1, vx - 1), (vy - 1, vx), (vy, vx - 1), (vy, vx)]
        return [(r, c) for r, c in candidates if 0 <= r < grid_size and 0 <= c < grid_size]

    grid_rows = " / ".join(
        " ".join(f"({r},{c})" for c in range(grid_size))
        for r in range(grid_size)
    )

    robot_lines = []
    idx = 0
    for vy in range(1, grid_size):
        for vx in range(1, grid_size):
            cells_str = " ".join(f"({r},{c})" for r, c in reachable_cells(vx, vy))
            robot_lines.append(f"- R{idx} (anchor {vy},{vx}): can reach {cells_str}")
            idx += 1

    static = load_prompt("domain.txt")
    # domain.txt의 Grid World / Robots 섹션을 동적 생성으로 교체
    # Action Nodes 이하는 그대로 유지
    action_start = static.find("## Action Nodes")
    static_actions = static[action_start:] if action_start != -1 else ""

    return "\n".join([
        f"## Grid World",
        f"- {grid_size}x{grid_size} grid. Cells are indexed as (row, col), row 0 = top, col 0 = left.",
        f"- Grid cells: {grid_rows}",
        f"",
        f"## Robots and Reachable Cells",
        *robot_lines,
        f"",
        static_actions,
    ]).strip()


_EXAMPLES = {
    3: """\
## Example 1 — Parallel (purple: R0+R1, orange: R2+R3, no overlap)
Target: Move purple_box to goal (1,2). Move orange_box to goal (2,2).
Initial state: purple_box at (0,0), orange_box at (2,0).

{
  "thought": "purple_box at (0,0): R0 picks from (0,0), relay (0,1), R1 picks from (0,1), places at goal (1,2). Robots: {R0,R1}. orange_box at (2,0): R2 picks from (2,0), relay (2,1), R3 picks from (2,1), places at goal (2,2). Robots: {R2,R3}. Sets disjoint → Parallel success_count=2.",
  "action_sequence": [
    "step 1 (parallel): R0 reach (0,0) pick purple_box | R2 reach (2,0) pick orange_box",
    "step 2 (parallel): R0 reach (0,1) place purple_box | R2 reach (2,1) place orange_box",
    "step 3 (parallel): R1 reach (0,1) pick purple_box | R3 reach (2,1) pick orange_box",
    "step 4 (parallel): R1 reach (1,2) place purple_box | R3 reach (2,2) place orange_box"
  ],
  "behavior_tree": "<root BTCPP_format=\\"4\\"><BehaviorTree ID=\\"robot-grid-llm\\"><ReactiveFallback><AllGoalsSatisfied/><Parallel success_count=\\"2\\"><Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"0,0\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Reach robot_id=\\"R0\\" cell_id=\\"0,0\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Pick robot_id=\\"R0\\"/></Sequence><Sequence><IsHolding robot_id=\\"R0\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"0,1\\"/><Reach robot_id=\\"R0\\" cell_id=\\"0,1\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"0,1\\"/><Place robot_id=\\"R0\\"/></Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"0,1\\"/><IsCollisionFree robot_id=\\"R1\\" cell_id=\\"0,1\\"/><Reach robot_id=\\"R1\\" cell_id=\\"0,1\\"/><IsRobotAt robot_id=\\"R1\\" cell_id=\\"0,1\\"/><Pick robot_id=\\"R1\\"/></Sequence><Sequence><IsHolding robot_id=\\"R1\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R1\\" cell_id=\\"1,2\\"/><Reach robot_id=\\"R1\\" cell_id=\\"1,2\\"/><IsRobotAt robot_id=\\"R1\\" cell_id=\\"1,2\\"/><Place robot_id=\\"R1\\"/></Sequence></Sequence><Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"2,0\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"2,0\\"/><Reach robot_id=\\"R2\\" cell_id=\\"2,0\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"2,0\\"/><Pick robot_id=\\"R2\\"/></Sequence><Sequence><IsHolding robot_id=\\"R2\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R2\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Place robot_id=\\"R2\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"2,1\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R3\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"2,1\\"/><Pick robot_id=\\"R3\\"/></Sequence><Sequence><IsHolding robot_id=\\"R3\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"2,2\\"/><Reach robot_id=\\"R3\\" cell_id=\\"2,2\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"2,2\\"/><Place robot_id=\\"R3\\"/></Sequence></Sequence></Parallel></ReactiveFallback></BehaviorTree><TreeNodesModel><Action ID=\\"Pick\\"/><Action ID=\\"Place\\"/><Action ID=\\"Reach\\"/><Condition ID=\\"AllGoalsSatisfied\\" editable=\\"true\\"/><Condition ID=\\"IsCollisionFree\\" editable=\\"true\\"/><Condition ID=\\"IsHolding\\" editable=\\"true\\"/><Condition ID=\\"IsRobotAt\\" editable=\\"true\\"/><Condition ID=\\"ItemAt\\" editable=\\"true\\"/></TreeNodesModel></root>"
}

## Example 2 — Sequential (purple: R2+R3, orange: R1+R2, shared R2)
Target: Move purple_box to goal (1,2). Move orange_box to goal (2,1).
Initial state: purple_box at (2,0), orange_box at (0,2).

{
  "thought": "purple_box at (2,0): R2 picks from (2,0), relay (2,1), R3 picks from (2,1), places at (1,2). Robots: {R2,R3}. orange_box at (0,2): R1 picks from (0,2), relay (1,1), R2 picks from (1,1), places at (2,1). Robots: {R1,R2}. Shared R2 → Sequential.",
  "action_sequence": [
    "step 1: R2 reach (2,0) pick purple_box",
    "step 2: R2 reach (2,1) place purple_box",
    "step 3: R3 reach (2,1) pick purple_box",
    "step 4: R3 reach (1,2) place purple_box",
    "step 5: R1 reach (0,2) pick orange_box",
    "step 6: R1 reach (1,1) place orange_box",
    "step 7: R2 reach (1,1) pick orange_box",
    "step 8: R2 reach (2,1) place orange_box"
  ],
  "behavior_tree": "<root BTCPP_format=\\"4\\"><BehaviorTree ID=\\"robot-grid-llm\\"><ReactiveFallback><AllGoalsSatisfied/><Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"2,0\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"2,0\\"/><Reach robot_id=\\"R2\\" cell_id=\\"2,0\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"2,0\\"/><Pick robot_id=\\"R2\\"/></Sequence><Sequence><IsHolding robot_id=\\"R2\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R2\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Place robot_id=\\"R2\\"/></Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"2,1\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R3\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"2,1\\"/><Pick robot_id=\\"R3\\"/></Sequence><Sequence><IsHolding robot_id=\\"R3\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"1,2\\"/><Reach robot_id=\\"R3\\" cell_id=\\"1,2\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"1,2\\"/><Place robot_id=\\"R3\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"0,2\\"/><IsCollisionFree robot_id=\\"R1\\" cell_id=\\"0,2\\"/><Reach robot_id=\\"R1\\" cell_id=\\"0,2\\"/><IsRobotAt robot_id=\\"R1\\" cell_id=\\"0,2\\"/><Pick robot_id=\\"R1\\"/></Sequence><Sequence><IsHolding robot_id=\\"R1\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R1\\" cell_id=\\"1,1\\"/><Reach robot_id=\\"R1\\" cell_id=\\"1,1\\"/><IsRobotAt robot_id=\\"R1\\" cell_id=\\"1,1\\"/><Place robot_id=\\"R1\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"1,1\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"1,1\\"/><Reach robot_id=\\"R2\\" cell_id=\\"1,1\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"1,1\\"/><Pick robot_id=\\"R2\\"/></Sequence><Sequence><IsHolding robot_id=\\"R2\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R2\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R2\\" cell_id=\\"2,1\\"/><Place robot_id=\\"R2\\"/></Sequence></Sequence></ReactiveFallback></BehaviorTree><TreeNodesModel><Action ID=\\"Pick\\"/><Action ID=\\"Place\\"/><Action ID=\\"Reach\\"/><Condition ID=\\"AllGoalsSatisfied\\" editable=\\"true\\"/><Condition ID=\\"IsCollisionFree\\" editable=\\"true\\"/><Condition ID=\\"IsHolding\\" editable=\\"true\\"/><Condition ID=\\"IsRobotAt\\" editable=\\"true\\"/><Condition ID=\\"ItemAt\\" editable=\\"true\\"/></TreeNodesModel></root>"
}""",

    5: """\
## Example 1 — Parallel (purple: R0+R4, orange: R3+R7, no overlap)
Target: Move purple_box to goal (2,1). Move orange_box to goal (2,3).
Initial state: purple_box at (0,0), orange_box at (0,4).

{
  "thought": "5x5 grid. R0(anchor 1,1): reaches (0,0)(0,1)(1,0)(1,1). R4(anchor 2,1): reaches (1,0)(1,1)(2,0)(2,1). R3(anchor 1,4): reaches (0,3)(0,4)(1,3)(1,4). R7(anchor 2,4): reaches (1,3)(1,4)(2,3)(2,4). purple_box at (0,0): R0 picks (0,0), places relay (1,0). R4 picks (1,0), places goal (2,1). Robots: {R0,R4}. orange_box at (0,4): R3 picks (0,4), places relay (1,3). R7 picks (1,3), places goal (2,3). Robots: {R3,R7}. Sets {R0,R4} and {R3,R7} disjoint → Parallel success_count=2.",
  "action_sequence": [
    "step 1 (parallel): R0 reach (0,0) pick purple_box | R3 reach (0,4) pick orange_box",
    "step 2 (parallel): R0 reach (1,0) place purple_box | R3 reach (1,3) place orange_box",
    "step 3 (parallel): R4 reach (1,0) pick purple_box | R7 reach (1,3) pick orange_box",
    "step 4 (parallel): R4 reach (2,1) place purple_box | R7 reach (2,3) place orange_box"
  ],
  "behavior_tree": "<root BTCPP_format=\\"4\\"><BehaviorTree ID=\\"robot-grid-llm\\"><ReactiveFallback><AllGoalsSatisfied/><Parallel success_count=\\"2\\"><Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"0,0\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Reach robot_id=\\"R0\\" cell_id=\\"0,0\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Pick robot_id=\\"R0\\"/></Sequence><Sequence><IsHolding robot_id=\\"R0\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"1,0\\"/><Reach robot_id=\\"R0\\" cell_id=\\"1,0\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"1,0\\"/><Place robot_id=\\"R0\\"/></Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"1,0\\"/><IsCollisionFree robot_id=\\"R4\\" cell_id=\\"1,0\\"/><Reach robot_id=\\"R4\\" cell_id=\\"1,0\\"/><IsRobotAt robot_id=\\"R4\\" cell_id=\\"1,0\\"/><Pick robot_id=\\"R4\\"/></Sequence><Sequence><IsHolding robot_id=\\"R4\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R4\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R4\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R4\\" cell_id=\\"2,1\\"/><Place robot_id=\\"R4\\"/></Sequence></Sequence><Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"0,4\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"0,4\\"/><Reach robot_id=\\"R3\\" cell_id=\\"0,4\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"0,4\\"/><Pick robot_id=\\"R3\\"/></Sequence><Sequence><IsHolding robot_id=\\"R3\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R3\\" cell_id=\\"1,3\\"/><Reach robot_id=\\"R3\\" cell_id=\\"1,3\\"/><IsRobotAt robot_id=\\"R3\\" cell_id=\\"1,3\\"/><Place robot_id=\\"R3\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"1,3\\"/><IsCollisionFree robot_id=\\"R7\\" cell_id=\\"1,3\\"/><Reach robot_id=\\"R7\\" cell_id=\\"1,3\\"/><IsRobotAt robot_id=\\"R7\\" cell_id=\\"1,3\\"/><Pick robot_id=\\"R7\\"/></Sequence><Sequence><IsHolding robot_id=\\"R7\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R7\\" cell_id=\\"2,3\\"/><Reach robot_id=\\"R7\\" cell_id=\\"2,3\\"/><IsRobotAt robot_id=\\"R7\\" cell_id=\\"2,3\\"/><Place robot_id=\\"R7\\"/></Sequence></Sequence></Parallel></ReactiveFallback></BehaviorTree><TreeNodesModel><Action ID=\\"Pick\\"/><Action ID=\\"Place\\"/><Action ID=\\"Reach\\"/><Condition ID=\\"AllGoalsSatisfied\\" editable=\\"true\\"/><Condition ID=\\"IsCollisionFree\\" editable=\\"true\\"/><Condition ID=\\"IsHolding\\" editable=\\"true\\"/><Condition ID=\\"IsRobotAt\\" editable=\\"true\\"/><Condition ID=\\"ItemAt\\" editable=\\"true\\"/></TreeNodesModel></root>"
}

## Example 2 — Sequential (purple: R0+R4, orange: R0+R5, shared R0)
Target: Move purple_box to goal (2,1). Move orange_box to goal (2,2).
Initial state: purple_box at (0,0), orange_box at (0,1).

{
  "thought": "5x5 grid. R0(anchor 1,1): reaches (0,0)(0,1)(1,0)(1,1). R4(anchor 2,1): reaches (1,0)(1,1)(2,0)(2,1). R5(anchor 2,2): reaches (1,1)(1,2)(2,1)(2,2). purple_box at (0,0): R0 picks (0,0), places relay (1,0). R4 picks (1,0), places goal (2,1). Robots: {R0,R4}. orange_box at (0,1): R0 picks (0,1), places relay (1,1). R5 picks (1,1), places goal (2,2). Robots: {R0,R5}. Shared R0 → Sequential.",
  "action_sequence": [
    "step 1: R0 reach (0,0) pick purple_box",
    "step 2: R0 reach (1,0) place purple_box",
    "step 3: R4 reach (1,0) pick purple_box",
    "step 4: R4 reach (2,1) place purple_box",
    "step 5: R0 reach (0,1) pick orange_box",
    "step 6: R0 reach (1,1) place orange_box",
    "step 7: R5 reach (1,1) pick orange_box",
    "step 8: R5 reach (2,2) place orange_box"
  ],
  "behavior_tree": "<root BTCPP_format=\\"4\\"><BehaviorTree ID=\\"robot-grid-llm\\"><ReactiveFallback><AllGoalsSatisfied/><Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"0,0\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Reach robot_id=\\"R0\\" cell_id=\\"0,0\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"0,0\\"/><Pick robot_id=\\"R0\\"/></Sequence><Sequence><IsHolding robot_id=\\"R0\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"1,0\\"/><Reach robot_id=\\"R0\\" cell_id=\\"1,0\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"1,0\\"/><Place robot_id=\\"R0\\"/></Sequence><Sequence><ItemAt item_id=\\"purple_box\\" cell_id=\\"1,0\\"/><IsCollisionFree robot_id=\\"R4\\" cell_id=\\"1,0\\"/><Reach robot_id=\\"R4\\" cell_id=\\"1,0\\"/><IsRobotAt robot_id=\\"R4\\" cell_id=\\"1,0\\"/><Pick robot_id=\\"R4\\"/></Sequence><Sequence><IsHolding robot_id=\\"R4\\" item_id=\\"purple_box\\"/><IsCollisionFree robot_id=\\"R4\\" cell_id=\\"2,1\\"/><Reach robot_id=\\"R4\\" cell_id=\\"2,1\\"/><IsRobotAt robot_id=\\"R4\\" cell_id=\\"2,1\\"/><Place robot_id=\\"R4\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"0,1\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"0,1\\"/><Reach robot_id=\\"R0\\" cell_id=\\"0,1\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"0,1\\"/><Pick robot_id=\\"R0\\"/></Sequence><Sequence><IsHolding robot_id=\\"R0\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R0\\" cell_id=\\"1,1\\"/><Reach robot_id=\\"R0\\" cell_id=\\"1,1\\"/><IsRobotAt robot_id=\\"R0\\" cell_id=\\"1,1\\"/><Place robot_id=\\"R0\\"/></Sequence><Sequence><ItemAt item_id=\\"orange_box\\" cell_id=\\"1,1\\"/><IsCollisionFree robot_id=\\"R5\\" cell_id=\\"1,1\\"/><Reach robot_id=\\"R5\\" cell_id=\\"1,1\\"/><IsRobotAt robot_id=\\"R5\\" cell_id=\\"1,1\\"/><Pick robot_id=\\"R5\\"/></Sequence><Sequence><IsHolding robot_id=\\"R5\\" item_id=\\"orange_box\\"/><IsCollisionFree robot_id=\\"R5\\" cell_id=\\"2,2\\"/><Reach robot_id=\\"R5\\" cell_id=\\"2,2\\"/><IsRobotAt robot_id=\\"R5\\" cell_id=\\"2,2\\"/><Place robot_id=\\"R5\\"/></Sequence></Sequence></ReactiveFallback></BehaviorTree><TreeNodesModel><Action ID=\\"Pick\\"/><Action ID=\\"Place\\"/><Action ID=\\"Reach\\"/><Condition ID=\\"AllGoalsSatisfied\\" editable=\\"true\\"/><Condition ID=\\"IsCollisionFree\\" editable=\\"true\\"/><Condition ID=\\"IsHolding\\" editable=\\"true\\"/><Condition ID=\\"IsRobotAt\\" editable=\\"true\\"/><Condition ID=\\"ItemAt\\" editable=\\"true\\"/></TreeNodesModel></root>"
}""",
}


def build_example_text(grid_size: int) -> str:
    if grid_size in _EXAMPLES:
        return _EXAMPLES[grid_size]
    # 등록된 grid_size가 없으면 가장 가까운 것 사용
    closest = min(_EXAMPLES.keys(), key=lambda k: abs(k - grid_size))
    return _EXAMPLES[closest]


def build_prompt(target: str, initial_state: str, grid_size: int = 3) -> tuple[str, str]:
    """
    논문 PipelinePromptTemplate 방식과 동일하게 조립:
      system  → system message
      task + domain + behaviortree + output_format + example + template → user message
    """
    system = load_prompt("system.txt")

    template = load_prompt("template.txt")
    template = template.replace("{target}", target).replace("{initial_state}", initial_state)

    user = "\n\n".join([
        load_prompt("task.txt"),
        build_domain_text(grid_size),
        load_prompt("behaviortree.txt"),
        load_prompt("output_format.txt"),
        build_example_text(grid_size),
        template,
    ])

    return system, user


# ─────────────────────────────────────────────
# Scene 생성 / 파싱
# ─────────────────────────────────────────────
def generate_random_scene(grid_size: int = 3, seed: int = None) -> dict:
    if seed is not None:
        random.seed(seed)
    all_cells = [(r, c) for r in range(grid_size) for c in range(grid_size)]
    used = set()

    def pick():
        available = [c for c in all_cells if c not in used]
        cell = random.choice(available)
        used.add(cell)
        return cell

    return {
        "purple_box": {"color": [167, 139, 179], "label": "PURPLE", "start": list(pick()), "goal": None},
        "orange_box":  {"color": [178, 132, 88],  "label": "ORANGE",  "start": list(pick()), "goal": None},
    }


def _normalize_cell(value):
    if value is None:
        return None
    if isinstance(value, tuple):
        return [int(value[0]), int(value[1])]
    if isinstance(value, list):
        return [int(value[0]), int(value[1])]
    raise ValueError(f"invalid cell value: {value}")


def _cell_to_str(cell) -> str:
    c = _normalize_cell(cell)
    return f"{c[0]},{c[1]}"


def _is_move_to_goal_command(command: str) -> bool:
    text = command.lower()
    return (
        ("goal" in text and ("all" in text or "boxes" in text or "items" in text))
        or "goal cells" in text
        or "their goals" in text
        or "목표" in text
    )


def _parse_explicit_goals_from_command(command: str, scene: dict, grid_size: int) -> dict | None:
    """Parse commands like 'Move purple_box from 0,0 to 2,0 ...'.

    Important: this function never changes item starts. It only extracts goal cells.
    Returns None when the command is not explicit enough.
    """
    text = command.replace("(", "").replace(")", "")
    updated = False
    result = {item_id: dict(v) for item_id, v in scene.items()}

    aliases = {
        "purple_box": ["purple_box", "purple", "보라", "보라색"],
        "orange_box": ["orange_box", "orange", "주황", "주황색"],
    }

    for item_id, names in aliases.items():
        if item_id not in result:
            continue
        for name in names:
            # Accept both 'from r,c to r,c' and just '<name> ... to r,c'.
            pat_from_to = re.compile(
                rf"{re.escape(name)}[^\n.;]*?from\s*(-?\d+)\s*,\s*(-?\d+)\s*to\s*(-?\d+)\s*,\s*(-?\d+)",
                re.IGNORECASE,
            )
            m = pat_from_to.search(text)
            if m:
                gr, gc = int(m.group(3)), int(m.group(4))
                if 0 <= gr < grid_size and 0 <= gc < grid_size:
                    result[item_id]["goal"] = [gr, gc]
                    updated = True
                    break

            pat_to = re.compile(
                rf"{re.escape(name)}[^\n.;]*?to\s*(-?\d+)\s*,\s*(-?\d+)",
                re.IGNORECASE,
            )
            m = pat_to.search(text)
            if m:
                gr, gc = int(m.group(1)), int(m.group(2))
                if 0 <= gr < grid_size and 0 <= gc < grid_size:
                    result[item_id]["goal"] = [gr, gc]
                    updated = True
                    break

    if not updated:
        return None

    goals = [tuple(v["goal"]) for v in result.values() if v.get("goal") is not None]
    if len(goals) != len(set(goals)):
        print(f"[WARN] 명령에서 중복 goal이 파싱됨: {goals}")
        return None
    return result


def apply_goal_command_without_llm(command: str, scene: dict, grid_size: int) -> tuple[dict, bool]:
    """Deterministic goal handling for cases where the world already defines goals.

    This avoids LLM changing current starts or confusing 'goal cell' with current cell.
    """
    explicit = _parse_explicit_goals_from_command(command, scene, grid_size)
    if explicit is not None:
        print("[INFO] 명령에서 목표 좌표를 직접 파싱했습니다:")
        for item_id, s in explicit.items():
            print(f"  {item_id}: {tuple(s['start'])} → goal {tuple(s['goal'])}")
        return explicit, True

    if _is_move_to_goal_command(command):
        missing = [item_id for item_id, s in scene.items() if s.get("goal") is None]
        if not missing:
            print("[INFO] world.py/scene에 정의된 goal_cell을 사용합니다:")
            for item_id, s in scene.items():
                print(f"  {item_id}: {tuple(s['start'])} → goal {tuple(s['goal'])}")
            return scene, True

    return scene, False


def interpret_goals_with_llm(command: str, scene: dict, llm: LLMProvider, grid_size: int = 3) -> tuple[dict, bool]:
    """
    자연어 명령을 LLM이 해석해서 각 박스의 goal 좌표를 결정.
    "서로 바꿔줘", "purple만 옮겨줘" 같은 명령도 처리 가능.
    """
    current_positions = "\n".join(
        f"  {item_id}: currently at {tuple(s['start'])}, predefined goal={tuple(s['goal']) if s.get('goal') is not None else None}"
        for item_id, s in scene.items()
    )
    cells = ", ".join(
        f"({r},{c})" for r in range(grid_size) for c in range(grid_size)
    )

    system = "You are a grid world task interpreter. Output only valid JSON."
    user = f"""A {grid_size}x{grid_size} grid has cells: {cells} (row, col), row 0 = top, col 0 = left.

Current box positions:
{current_positions}

User command: "{command}"

Determine the goal cell for each box based on the command.
Rules:
- Output goal cells only. Never change or infer current/start positions.
- If the command says "goal cell", "goal cells", or "their goals", use the predefined goal values shown above.
- If the command explicitly says "from A to B", use only B as the goal. Ignore A because current positions are fixed by the world state.
- Two boxes cannot share the same goal cell.
- Goal cells must be valid grid cells within the {grid_size}x{grid_size} grid.
- If the command says "swap", exchange the current positions of the two boxes.
- If only one box is mentioned, keep the other box's goal as its predefined goal if available, otherwise its current position.

Output ONLY this JSON:
{{
  "purple_box": [row, col],
  "orange_box": [row, col]
}}"""

    print("[INFO] 명령 해석 중...")
    prompt = "\n\n".join([
        "### SYSTEM",
        system,
        "### USER",
        user,
        "",
        "Return valid JSON only. Do not include markdown fences or explanations outside JSON.",
    ])
    raw = llm.generate(prompt, response_format="json")

    try:
        goals = json.loads(raw)

        for item_id, goal in goals.items():
            if item_id not in scene:
                continue
            r, c = int(goal[0]), int(goal[1])
            if not (0 <= r < grid_size and 0 <= c < grid_size):
                print(f"[WARN] LLM이 범위 밖 goal 반환: {item_id}={goal}")
                return scene, False

        valid_goals = [tuple(goals[k]) for k in scene if k in goals]
        if len(set(valid_goals)) != len(valid_goals):
            print(f"[WARN] LLM이 중복 goal 반환: {goals}")
            return scene, False

        for item_id in scene:
            if item_id in goals:
                scene[item_id]["goal"] = [int(goals[item_id][0]), int(goals[item_id][1])]

        print("[INFO] LLM이 해석한 목표:")
        for item_id, s in scene.items():
            print(f"  {item_id}: {tuple(s['start'])} → goal {tuple(s['goal'])}")

        return scene, True

    except Exception as e:
        print(f"[WARN] goal 해석 실패: {e}\n[RAW] {raw}")
        return scene, False


def prompt_user_goals(scene: dict, grid_size: int = 3) -> dict:
    used_goals = set()
    print("\n목표 셀을 직접 입력하세요 (row,col 형식, 예: 1,2)")
    for item_id in scene:
        while True:
            raw = input(f"  {item_id} goal: ").strip()
            try:
                r, c = map(int, raw.split(","))
                cell = (r, c)
                if not (0 <= r < grid_size and 0 <= c < grid_size):
                    print(f"  [오류] 0~{grid_size-1} 범위로 입력하세요")
                elif cell in used_goals:
                    print(f"  [오류] 이미 사용된 목표 셀입니다")
                else:
                    scene[item_id]["goal"] = list(cell)
                    used_goals.add(cell)
                    break
            except Exception:
                print("  [오류] row,col 형식으로 입력하세요 (예: 1,2)")
    return scene


def scene_to_initial_state(scene: dict) -> str:
    lines = []
    for item_id, s in scene.items():
        lines.append(f"  {item_id}: cell={tuple(s['start'])}, held_by=None, goal={tuple(s['goal'])}")
    lines.append("  All robots: holding=empty")
    return "\n".join(lines)


def scene_to_target(scene: dict) -> str:
    parts = []
    for item_id, s in scene.items():
        parts.append(f"Move {item_id} from {tuple(s['start'])} to goal {tuple(s['goal'])}")
    return ". ".join(parts) + ". Use Parallel nodes where robots can act simultaneously."


# ─────────────────────────────────────────────
# LLM 호출
# ─────────────────────────────────────────────
def call_llm(system: str, user: str, llm: LLMProvider) -> str:
    """Returns raw response string using the project LLMProvider interface."""
    print(f"[INFO] BT 생성 중... (model: {llm.model_name})")
    prompt = "\n\n".join([
        "### SYSTEM",
        system,
        "### USER",
        user,
        "",
        "Return valid JSON only. Do not include markdown fences or explanations outside JSON.",
    ])
    return llm.generate(prompt, response_format="json")


# ─────────────────────────────────────────────
# 파싱 / 검증 / 저장
# ─────────────────────────────────────────────
def parse_response(raw: str) -> dict:
    """JSON 파싱 → { thought, action_sequence, behavior_tree }"""
    return json.loads(raw)


def validate_xml(xml_str: str) -> bool:
    import xml.etree.ElementTree as ET
    try:
        ET.fromstring(xml_str)
        return True
    except ET.ParseError as e:
        print(f"[WARN] XML 파싱 오류: {e}")
        return False


def print_bt_tree(xml_str: str):
    import xml.etree.ElementTree as ET

    CONTROL  = {"Sequence","ReactiveSequence","Fallback","ReactiveFallback","Parallel"}
    ACTION   = {"Reach","Pick","Place"}

    def label(elem: ET.Element) -> str:
        tag = elem.tag
        a = elem.attrib
        if tag == "Parallel":
            return f"Parallel(success={a.get('success_count','?')})"
        if tag in ("Reach",):
            return f"Reach  [{a.get('robot_id','')} → {a.get('cell_id','')}]"
        if tag in ("Pick","Place"):
            return f"{tag}  [{a.get('robot_id','')}]"
        if tag == "ItemAt":
            return f"ItemAt  [{a.get('item_id','')} @ {a.get('cell_id','')}]"
        if tag == "IsHolding":
            return f"IsHolding  [{a.get('robot_id','')} holds {a.get('item_id','')}]"
        if tag in ("IsCollisionFree","IsRobotAt"):
            return f"{tag}  [{a.get('robot_id','')} → {a.get('cell_id','')}]"
        return tag

    def _print(elem: ET.Element, prefix: str = "", is_last: bool = True):
        connector = "└── " if is_last else "├── "
        print(prefix + connector + label(elem))
        child_prefix = prefix + ("    " if is_last else "│   ")
        children = list(elem)
        for i, child in enumerate(children):
            _print(child, child_prefix, i == len(children) - 1)

    try:
        root = ET.fromstring(xml_str)
        bt = root.find("BehaviorTree")
        entry = list(bt)[0] if bt is not None and len(bt) else root
        print(label(entry))
        children = list(entry)
        for i, child in enumerate(children):
            _print(child, "", i == len(children) - 1)
    except Exception as e:
        print(f"  (트리 출력 실패: {e})")


def save_xml(xml_str: str, path: str):
    with open(path, "w", encoding="utf-8") as f:
        f.write(xml_str)
    print(f"[INFO] BT XML 저장: {path}")


def save_scene(scene: dict, path: str):
    with open(path, "w") as f:
        json.dump(scene, f, indent=2)
    print(f"[INFO] Scene 저장: {path}")


# ─────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────
def _default_scene_from_world(grid_size: int) -> dict:
    """Create the same initial scene as scenarios.robot_grid.world.GridWorld.

    One-Step generation now produces only BT XML. The simulator world is not
    loaded from scene.json, so the generator must use the same fixed world.py
    starts/goals to keep XML and simulation consistent.
    """
    from scenarios.robot_grid.world import build_item_styles

    styles = build_item_styles(grid_size)
    return {
        item_id: {
            "color": list(style["color"]),
            "label": style["label"],
            "start": list(style["start"]),
            "goal": list(style["goal"]) if style.get("goal") is not None else None,
        }
        for item_id, style in styles.items()
    }


def _print_grid_and_starts(scene: dict, grid_size: int) -> None:
    row_width = grid_size * 6
    print(f"\n┌─ 그리드 ({grid_size}x{grid_size}) " + "─" * row_width + "┐")
    for r in range(grid_size):
        row = "  ".join(f"({r},{c})" for c in range(grid_size))
        print(f"│  {row}")
    print("└" + "─" * (row_width + 4) + "┘")
    print("\n박스 시작 위치:")
    for iid, item in scene.items():
        print(f"  {iid}: {tuple(item['start'])} → goal {tuple(item['goal']) if item.get('goal') is not None else None}")


def _resolve_task_and_scene(task: str | None, scene: dict, llm: LLMProvider, grid_size: int) -> tuple[str, dict]:
    """Resolve natural-language command into item goals without changing starts."""
    if not task:
        _print_grid_and_starts(scene, grid_size)
        task = input("\n명령 > ").strip()

    if not task:
        scene = prompt_user_goals(scene, grid_size)
        return scene_to_target(scene), scene

    scene, ok = apply_goal_command_without_llm(task, scene, grid_size)
    if not ok:
        scene, ok = interpret_goals_with_llm(task, scene, llm, grid_size)
    if not ok:
        print("[INFO] LLM 해석 실패 → 직접 입력")
        scene = prompt_user_goals(scene, grid_size)

    for item in scene.values():
        if item.get("goal") is None:
            scene = prompt_user_goals(scene, grid_size)
            break

    return scene_to_target(scene), scene


def _generate_bt_xml(config: dict, task: str | None, output_path: str, random_scene: bool = False, seed: int | None = None) -> str:
    llm = create_llm_provider(config)
    grid_size = int(config.get("scenario", {}).get("grid_size", 3))

    if random_scene:
        print("[WARN] --random은 XML 생성에는 반영되지만, 현재 world.py 시뮬레이터는 고정 scene을 사용합니다.")
        print("[WARN] 실행까지 맞추려면 world.py도 같은 random scene을 읽도록 별도 수정해야 합니다.")
        scene = generate_random_scene(grid_size=grid_size, seed=seed)
        for iid, item in scene.items():
            print(f"  {iid}: {tuple(item['start'])}")
    else:
        scene = _default_scene_from_world(grid_size)

    task, scene = _resolve_task_and_scene(task, scene, llm, grid_size)

    initial_state = scene_to_initial_state(scene)
    system_msg, user_msg = build_prompt(target=task, initial_state=initial_state, grid_size=grid_size)

    # Goal 해석 단계의 LLM 호출은 One-Step BT 생성 비용에서 제외
    llm.call_count = 0
    llm.total_prompt_tokens = 0
    llm.total_completion_tokens = 0
    if hasattr(llm, "total_tokens"):
        llm.total_tokens = 0

    print(f"[INFO] BT 생성 중... (model: {llm.model_name})")
    t0 = time.monotonic()
    raw = call_llm(system_msg, user_msg, llm)
    elapsed = time.monotonic() - t0

    try:
        parsed = parse_response(raw)
    except json.JSONDecodeError as e:
        print(f"[ERROR] JSON 파싱 실패: {e}")
        print(f"[RAW]\n{raw}")
        sys.exit(1)

    print(f"\n── Thought ──\n{parsed.get('thought', '')}")
    print("\n── Action Sequence ──")
    for step in parsed.get("action_sequence", []):
        print(f"  {step}")

    bt_xml = parsed.get("behavior_tree", "").replace('\\"', '"')
    print("\n── Generated BT ──")
    print_bt_tree(bt_xml)
    print()

    valid = validate_xml(bt_xml)
    if not valid:
        print("[WARN] XML이 유효하지 않습니다. 저장은 하지만 확인 필요.")

    save_xml(bt_xml, output_path)

    print("─" * 50)
    print(f"[SUMMARY] model={llm.model_name}  time={elapsed:.1f}s  xml_valid={valid}")
    llm.print_stats()
    print("─" * 50)
    print(f"[NEXT] config_robot_grid.yaml에서 behavior_tree_xml: \"{os.path.basename(output_path)}\" 확인")
    print(f"[NEXT] generation_mode: \"one_step\" 확인 후 main.py 실행")
    return output_path


def main():
    parser = argparse.ArgumentParser(description="One-step BT generation (ICRA 2025 Scheme 1)")
    parser.add_argument("--config", type=str, default="config_robot_grid.yaml")
    parser.add_argument("--task", type=str, default=None)
    parser.add_argument("--random", action="store_true", help="박스 위치 랜덤 생성. 현재 고정 world.py 실행과는 불일치할 수 있음")
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--output", type=str, default=OUTPUT_XML)
    args = parser.parse_args()

    config = load_config(args.config)
    _generate_bt_xml(config, args.task, args.output, random_scene=args.random, seed=args.seed)


def run_generation(config: dict) -> str:
    """Backward-compatible helper. BTRunner no longer calls this automatically."""
    return _generate_bt_xml(config, task=None, output_path=OUTPUT_XML, random_scene=False, seed=None)


if __name__ == "__main__":
    main()
