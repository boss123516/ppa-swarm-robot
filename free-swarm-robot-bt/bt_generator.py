"""
bt_generator.py
===============

Claude-based Instance-Specific Local BT generator.

Role:
    GlobalPlan + TaskSpec
    -> Instance-Specific-Local-BTs/Instance_robot_{id}.xml

Important:
    - This module does NOT generate the final IdenticalBT.
    - This module only converts the given GlobalPlan into robot-specific
      local BT examples.
    - Claude must be called for every robot:
        1. active robots -> active instance-specific BT
        2. inactive robots -> idle instance-specific BT
    - Claude must not invent new tasks, allocations, cubes, or routes.
    - The generated instance BTs are demonstrations for bt_synthesizer.py.
    - Final abstraction into ProblemSolvingBT and IdenticalBT is handled by
      bt_synthesizer.py.

Pipeline position:
    swarm_pipeline.py Step 3:
        GlobalPlan + TaskSpec -> Instance-Specific Local BTs

Then:
    bt_synthesizer.py Step 1:
        Instance-Specific Local BTs -> ProblemSolvingBT.xml

    bt_synthesizer.py Step 2:
        SelectContributableCube + AllocationCheck + ProblemSolvingBT.xml
        -> IdenticalBT.xml
"""

from __future__ import annotations

import json
import os
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import anthropic

from config import ANTHROPIC_API_KEY, LLM_MODEL, GRID_SIZE, TOTAL_ROBOTS

BT_OUTPUT_DIR = "Instance-Specific-Local-BTs"


# ---------------------------------------------------------------------
# Utility
# ---------------------------------------------------------------------
def _require_claude_ready() -> None:
    if not ANTHROPIC_API_KEY:
        raise RuntimeError(
            "ANTHROPIC_API_KEY is missing. "
            "Set it in your environment or .env before running bt_generator.py."
        )


def _strip_markdown_fence(text: str) -> str:
    return re.sub(
        r"^```xml\s*|^```\s*|```\s*$",
        "",
        text.strip(),
        flags=re.MULTILINE,
    ).strip()


def _pretty_json(data: Any) -> str:
    return json.dumps(data, indent=2, ensure_ascii=False)


def _write_xml(path: Path, xml_text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)

    with open(path, "w", encoding="utf-8") as f:
        f.write(xml_text.strip())
        f.write("\n")


# ---------------------------------------------------------------------
# GlobalPlan parsing
# ---------------------------------------------------------------------
def _extract_robot_plans(global_plan: dict) -> list[dict]:
    """
    Extract robot plans from common global_plan formats.

    Expected primary format:
        {
          "robot_plans": [
            {"robot_id": 1, ...},
            ...
          ]
        }

    Fallback formats are handled lightly to avoid crashing during development.
    """
    if "robot_plans" in global_plan and isinstance(global_plan["robot_plans"], list):
        return global_plan["robot_plans"]

    if "plans" in global_plan and isinstance(global_plan["plans"], list):
        return global_plan["plans"]

    if "robots" in global_plan and isinstance(global_plan["robots"], list):
        return global_plan["robots"]

    raise ValueError(
        "Cannot find robot plans in global_plan. "
        "Expected key: robot_plans, plans, or robots."
    )


def _robot_id_from_plan(robot_plan: dict, fallback_id: int) -> int:
    """
    Extract robot_id from one robot plan.

    Supported examples:
        {"robot_id": 3}
        {"robot": "robot_3"}
        {"id": "R3"}
        {"rid": 3}
    """
    for key in ["robot_id", "robot", "id", "rid"]:
        if key in robot_plan:
            raw = robot_plan[key]

            if isinstance(raw, int):
                return raw

            raw = str(raw)
            digits = "".join(ch for ch in raw if ch.isdigit())
            if digits:
                return int(digits)

    return fallback_id


# ---------------------------------------------------------------------
# XML validation
# ---------------------------------------------------------------------
def _validate_instance_bt(xml_text: str) -> None:
    """
    Validate an instance-specific local BT example.

    Active instance BTs may contain concrete zone/cube values because they are
    examples generated from a specific GlobalPlan.

    Idle instance BTs are also allowed:
        <Sequence name="Idle"/>

    Instance BTs must not contain final decision/coordination nodes:
        - SelectContributableCube
        - AllocationCheck
        - ContributionCheck
        - FindContributableCube
        - ReturnHome
        - SafetyCheck
    """
    forbidden_tokens = [
        "SelectContributableCube",
        "AllocationCheck",
        "ContributionCheck",
        "FindContributableCube",
        "ReturnHome",
        "SafetyCheck",
    ]

    for token in forbidden_tokens:
        if token in xml_text:
            raise ValueError(f"Forbidden token in instance BT: {token}")

    root = ET.fromstring(xml_text)

    allowed_tags = {
        "root",
        "BehaviorTree",
        "Sequence",
        "Selector",
        "Fallback",
        "ReactiveSequence",
        "ReactiveFallback",
        "Reach",
        "Pick",
        "Place",
    }

    found_tags = [elem.tag for elem in root.iter()]

    for tag in found_tags:
        if tag not in allowed_tags:
            raise ValueError(f"Unknown or disallowed tag in instance BT: <{tag}>")

    sequence_nodes = [elem for elem in root.iter() if elem.tag == "Sequence"]
    is_idle_bt = any(seq.get("name") == "Idle" for seq in sequence_nodes)

    if is_idle_bt:
        return

    if "Reach" not in found_tags:
        raise ValueError("Active instance BT must contain at least one <Reach/> node.")

    if "Pick" not in found_tags:
        raise ValueError("Active instance BT must contain at least one <Pick/> node.")

    if "Place" not in found_tags:
        raise ValueError("Active instance BT must contain at least one <Place/> node.")


# ---------------------------------------------------------------------
# Prompt builders
# ---------------------------------------------------------------------
def _build_instance_bt_prompt(
    robot_id: int,
    robot_plan: dict,
    global_plan: dict,
    task_spec: dict,
) -> str:
    """
    Build the constrained prompt for one active robot-specific local BT example.

    Claude is only allowed to render the provided robot_plan into XML.
    It must not invent or alter the plan.
    """
    return f"""
You are a Behavior Tree XML renderer for a multi-robot cube relay system.

You MUST generate one instance-specific local BT XML for robot {robot_id}.

This robot has an active local plan in the provided GlobalPlan.

Your role is strictly limited:
- You convert the provided robot-specific plan into BT XML.
- You do NOT create a new plan.
- You do NOT change task allocation.
- You do NOT change the order of the given robot plan.
- You do NOT generate the final IdenticalBT.
- You do NOT include decentralized decision nodes.
- You do NOT include SelectContributableCube.
- You do NOT include AllocationCheck.
- You do NOT include ContributionCheck.
- You do NOT include FindContributableCube.
- You do NOT include ReturnHome.
- You do NOT include SafetyCheck.

Grid context:
- GRID_SIZE = {GRID_SIZE}
- TOTAL_ROBOTS = {TOTAL_ROBOTS}

Allowed XML tags:
- root
- BehaviorTree
- Sequence
- Selector
- Reach
- Pick
- Place

Instance-specific values are allowed here.
For example, concrete zone numbers and cube IDs may appear because this is an
example generated from a specific GlobalPlan.

However, this file is only a demonstration.
It will later be used by bt_synthesizer.py to infer a generic ProblemSolvingBT.

TaskSpec:
{_pretty_json(task_spec)}

Full GlobalPlan:
{_pretty_json(global_plan)}

Robot-specific plan for robot {robot_id}:
{_pretty_json(robot_plan)}

Expected behavior:
- If the robot plan says to pick a cube at a zone, represent it as:
  <Reach zone="..."/>
  <Pick cube="..."/>
- If the robot plan says to place or move the cube to a zone, represent it as:
  <Reach zone="..."/>
  <Place zone="..."/>
- Preserve the provided plan order.
- Do not add extra actions that are not implied by the robot plan.
- Do not add ReturnHome. Home/safe-posture motion is handled by the low-level motion sequence.

Output format:
- Output XML only.
- Do not include markdown fences.
- Do not include explanations.
- Do not include comments.

Required XML shape:
<root BTCPP_format="4">
  <BehaviorTree ID="InstanceBT_R{robot_id}">
    <Sequence>
      ...
    </Sequence>
  </BehaviorTree>
</root>
"""


def _build_idle_instance_bt_prompt(
    robot_id: int,
    global_plan: dict,
    task_spec: dict,
) -> str:
    """
    Build the constrained prompt for one idle robot-specific local BT example.

    Claude must still generate the XML.
    The robot has no contribution in the current GlobalPlan.
    """
    return f"""
You are a Behavior Tree XML renderer for a multi-robot cube relay system.

You MUST generate one instance-specific local BT XML for robot {robot_id}.

Context:
- This robot does not appear in the active robot plans of the provided GlobalPlan.
- Therefore, this robot has no local manipulation to perform in this concrete task instance.
- You must represent this as an idle instance-specific BT example.

Your role is strictly limited:
- You do NOT create a new task.
- You do NOT assign this robot to any cube.
- You do NOT invent a route.
- You do NOT add Reach, Pick, or Place actions.
- You do NOT generate the final IdenticalBT.
- You do NOT include decentralized decision nodes.
- You do NOT include SelectContributableCube.
- You do NOT include AllocationCheck.
- You do NOT include ContributionCheck.
- You do NOT include FindContributableCube.
- You do NOT include ReturnHome.
- You do NOT include SafetyCheck.

Grid context:
- GRID_SIZE = {GRID_SIZE}
- TOTAL_ROBOTS = {TOTAL_ROBOTS}

TaskSpec:
{_pretty_json(task_spec)}

Full GlobalPlan:
{_pretty_json(global_plan)}

Allowed XML tags:
- root
- BehaviorTree
- Sequence

Required meaning:
- The BT must indicate that robot {robot_id} is idle in this instance.
- Use an empty Sequence with name="Idle".
- Do not add any action nodes.

Output format:
- Output XML only.
- Do not include markdown fences.
- Do not include explanations.
- Do not include comments.

Required XML shape:
<root BTCPP_format="4">
  <BehaviorTree ID="InstanceBT_R{robot_id}">
    <Sequence name="Idle"/>
  </BehaviorTree>
</root>
"""


# ---------------------------------------------------------------------
# Claude generation
# ---------------------------------------------------------------------
def generate_instance_bt_for_robot(
    robot_id: int,
    robot_plan: dict,
    global_plan: dict,
    task_spec: dict,
    output_dir: str = BT_OUTPUT_DIR,
) -> Path:
    """
    Generate one active robot-specific local BT XML using Claude.
    """
    _require_claude_ready()

    prompt = _build_instance_bt_prompt(
        robot_id=robot_id,
        robot_plan=robot_plan,
        global_plan=global_plan,
        task_spec=task_spec,
    )

    print(f"[BT GENERATOR] Calling Claude API for Instance_robot_{robot_id}.xml...")

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)
    response = client.messages.create(
        model=LLM_MODEL,
        max_tokens=2048,
        messages=[
            {
                "role": "user",
                "content": prompt,
            }
        ],
    )

    xml_text = _strip_markdown_fence(response.content[0].text)
    _validate_instance_bt(xml_text)

    output_path = Path(output_dir) / f"Instance_robot_{robot_id}.xml"
    _write_xml(output_path, xml_text)

    print(f"[SAVED] {output_path}")
    return output_path


def generate_idle_bt_for_robot(
    robot_id: int,
    global_plan: dict,
    task_spec: dict,
    output_dir: str = BT_OUTPUT_DIR,
) -> Path:
    """
    Generate one idle robot-specific local BT XML using Claude.

    This is used when the robot has no active contribution in the current
    GlobalPlan, but we still want a complete instance BT set.
    """
    _require_claude_ready()

    prompt = _build_idle_instance_bt_prompt(
        robot_id=robot_id,
        global_plan=global_plan,
        task_spec=task_spec,
    )

    print(f"[BT GENERATOR] Calling Claude API for Instance_robot_{robot_id}.xml (idle)...")

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)
    response = client.messages.create(
        model=LLM_MODEL,
        max_tokens=1024,
        messages=[
            {
                "role": "user",
                "content": prompt,
            }
        ],
    )

    xml_text = _strip_markdown_fence(response.content[0].text)
    _validate_instance_bt(xml_text)

    output_path = Path(output_dir) / f"Instance_robot_{robot_id}.xml"
    _write_xml(output_path, xml_text)

    print(f"[SAVED] {output_path} (idle)")
    return output_path


# ---------------------------------------------------------------------
# Main generation
# ---------------------------------------------------------------------
def generate_bt_files(
    global_plan: dict,
    task_spec: dict,
    output_dir: str = BT_OUTPUT_DIR,
    clean_output_dir: bool = True,
) -> list[Path]:
    """
    Generate instance-specific local BT XML files.

    Existing behavior:
        - Generate active instance BTs only for robots that appear in GlobalPlan.

    Added behavior:
        - After active BT generation, call Claude to create Idle BTs for robots
          that do not appear in GlobalPlan.
        - This keeps the instance BT set complete without changing active
          robot-specific BT generation logic.

    Scalability:
        - TOTAL_ROBOTS comes from config.py.
        - 4x4 grid -> 9 files
        - 5x5 grid -> 16 files
        - 6x6 grid -> 25 files
        - 7x7 grid -> 36 files.

    Args:
        global_plan:
            Deterministic A* / global planner result.
        task_spec:
            Parsed task specification.
        output_dir:
            Directory where Instance_robot_{id}.xml files are saved.
        clean_output_dir:
            If True, old generated XML files are removed first.

    Returns:
        List of generated XML file paths.
    """
    _require_claude_ready()

    output_path = Path(output_dir)

    if clean_output_dir and output_path.exists():
        shutil.rmtree(output_path)

    output_path.mkdir(parents=True, exist_ok=True)

    robot_plans = _extract_robot_plans(global_plan)

    generated_paths: list[Path] = []
    generated_robot_ids: set[int] = set()

    print("\n[BT GENERATOR] Instance-Specific Local BT generation start")
    print(f"[BT GENERATOR] GRID_SIZE: {GRID_SIZE}")
    print(f"[BT GENERATOR] TOTAL_ROBOTS expected: {TOTAL_ROBOTS}")
    print(f"[BT GENERATOR] Active robot plans: {len(robot_plans)}")

    # 1. Keep the original behavior:
    #    Generate active BTs only for robots that appear in GlobalPlan.
    for index, robot_plan in enumerate(robot_plans, start=1):
        robot_id = _robot_id_from_plan(robot_plan, fallback_id=index)

        if robot_id < 1 or robot_id > TOTAL_ROBOTS:
            print(
                f"[WARNING] robot_id={robot_id} is outside valid range "
                f"1~{TOTAL_ROBOTS}. Skipping this plan."
            )
            continue

        generated_path = generate_instance_bt_for_robot(
            robot_id=robot_id,
            robot_plan=robot_plan,
            global_plan=global_plan,
            task_spec=task_spec,
            output_dir=output_dir,
        )

        generated_paths.append(generated_path)
        generated_robot_ids.add(int(robot_id))

    # 2. New behavior:
    #    Fill missing robots with Claude-generated Idle instance BTs.
    for robot_id in range(1, TOTAL_ROBOTS + 1):
        if robot_id in generated_robot_ids:
            continue

        generated_path = generate_idle_bt_for_robot(
            robot_id=robot_id,
            global_plan=global_plan,
            task_spec=task_spec,
            output_dir=output_dir,
        )

        generated_paths.append(generated_path)

    print("[BT GENERATOR] Instance-Specific Local BT generation complete")
    return generated_paths


# ---------------------------------------------------------------------
# Standalone execution for debugging
# ---------------------------------------------------------------------
def _load_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


if __name__ == "__main__":
    if not os.path.exists("global_plan.json") or not os.path.exists("task_spec.json"):
        raise FileNotFoundError(
            "global_plan.json and task_spec.json are required for standalone execution. "
            "Usually, run swarm_pipeline.py instead."
        )

    task_spec_data = _load_json("task_spec.json")
    global_plan_data = _load_json("global_plan.json")

    generate_bt_files(global_plan_data, task_spec_data)