"""
bt_synthesizer.py
================

Claude-based BT synthesis module.

Role:
    Step 1:
        Instance-Specific-Local-BTs/*.xml
        -> ProblemSolvingBT.xml

    Step 2:
        ProblemSolvingBT.xml + predefined decentralized coordination nodes
        -> IdenticalBT.xml

Important:
    - Claude must be called.
    - This module performs the abstraction/synthesis step.
    - Instance-specific BT examples may contain concrete robot IDs, cube IDs,
      and zone IDs.
    - ProblemSolvingBT must remove instance-specific details and extract the
      common manipulation principle.
    - IdenticalBT must combine:
        1. a local contribution-selection node,
        2. an allocation/conflict-resolution node,
        3. the synthesized ProblemSolvingBT.
    - The final IdenticalBT must remain instance-agnostic.
    - The final IdenticalBT must not include hardcoded robot IDs, cube IDs,
      zone IDs, or ReturnHome.

Design note:
    This file intentionally does not provide Claude with the final XML answer.
    Claude is given the node contract, constraints, and instance-specific BT
    examples, then asked to synthesize the generic BT structure.
"""

from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import anthropic

from config import ANTHROPIC_API_KEY, LLM_MODEL


BT_INPUT_DIR = "Instance-Specific-Local-BTs"
PROBLEM_SOLVING_BT_FILE = "ProblemSolvingBT.xml"
IDENTICAL_BT_FILE = "IdenticalBT.xml"


# ---------------------------------------------------------------------
# Utility
# ---------------------------------------------------------------------
def _require_claude_ready() -> None:
    if not ANTHROPIC_API_KEY:
        raise RuntimeError(
            "ANTHROPIC_API_KEY is missing. "
            "Set it in your environment or .env before running bt_synthesizer.py."
        )


def _strip_markdown_fence(text: str) -> str:
    return re.sub(
        r"^```xml\s*|^```\s*|```\s*$",
        "",
        text.strip(),
        flags=re.MULTILINE,
    ).strip()


def _strip_xml_declaration(text: str) -> str:
    return re.sub(r"<\?xml[^?]*\?>\s*", "", text).strip()


def _call_claude(prompt: str, max_tokens: int = 4096) -> str:
    """
    Claude API call is mandatory.
    """
    _require_claude_ready()

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)

    response = client.messages.create(
        model=LLM_MODEL,
        max_tokens=max_tokens,
        messages=[
            {
                "role": "user",
                "content": prompt,
            }
        ],
    )

    return _strip_markdown_fence(response.content[0].text)


def _write_text(path: str | Path, text: str) -> None:
    with open(path, "w", encoding="utf-8") as f:
        f.write(text.strip())
        f.write("\n")


def _load_instance_bts(input_dir: str = BT_INPUT_DIR) -> str:
    """
    Load all generated instance-specific local BT XML files.
    """
    root = Path(input_dir)

    if not root.exists():
        raise FileNotFoundError(
            f"{input_dir} does not exist. "
            "Run bt_generator.generate_bt_files() first."
        )

    files = sorted(root.glob("*.xml"))

    if not files:
        raise FileNotFoundError(
            f"No XML files found in {input_dir}. "
            "Run bt_generator.generate_bt_files() first."
        )

    chunks: list[str] = []

    for path in files:
        content = path.read_text(encoding="utf-8").strip()
        chunks.append(f"--- {path.name} ---\n{content}")

    return "\n\n".join(chunks)


# ---------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------
def _validate_problem_solving_bt(xml_text: str) -> None:
    """
    Validate that ProblemSolvingBT is generic and instance-agnostic.

    ProblemSolvingBT should contain only the common manipulation pattern.
    It must not contain decision/coordination nodes or concrete instance values.
    """
    forbidden_tokens = [
        "SelectContributableCube",
        "AllocationCheck",
        "ContributionCheck",
        "FindContributableCube",
        "ReturnHome",
        "SafetyCheck",
        "Instance_robot",
        "robot_",
        "R1",
        "R2",
        "R3",
        "R4",
        "R5",
        "R6",
        "R7",
        "R8",
        "R9",
        "zone=\"1\"",
        "zone=\"2\"",
        "zone=\"3\"",
        "zone=\"4\"",
        "zone=\"5\"",
        "zone=\"6\"",
        "zone=\"7\"",
        "zone=\"8\"",
        "zone=\"9\"",
        "zone=\"10\"",
        "zone=\"11\"",
        "zone=\"12\"",
        "zone=\"13\"",
        "zone=\"14\"",
        "zone=\"15\"",
        "zone=\"16\"",
    ]

    for token in forbidden_tokens:
        if token in xml_text:
            raise ValueError(f"Forbidden token found in ProblemSolvingBT: {token}")

    root = ET.fromstring(xml_text)

    allowed_tags = {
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
            raise ValueError(f"Unknown tag in ProblemSolvingBT: <{tag}>")

    reach_nodes = [elem for elem in root.iter() if elem.tag == "Reach"]
    pick_nodes = [elem for elem in root.iter() if elem.tag == "Pick"]
    place_nodes = [elem for elem in root.iter() if elem.tag == "Place"]

    if len(reach_nodes) != 2:
        raise ValueError("ProblemSolvingBT must contain exactly two Reach nodes.")

    if len(pick_nodes) != 1:
        raise ValueError("ProblemSolvingBT must contain exactly one Pick node.")

    if len(place_nodes) != 1:
        raise ValueError("ProblemSolvingBT must contain exactly one Place node.")

    if reach_nodes[0].get("zone") != "{cube_current_zone}":
        raise ValueError('First Reach must use zone="{cube_current_zone}".')

    if pick_nodes[0].get("cube") != "{target_cube}":
        raise ValueError('Pick must use cube="{target_cube}".')

    if reach_nodes[1].get("zone") != "{closer_zone}":
        raise ValueError('Second Reach must use zone="{closer_zone}".')

    if place_nodes[0].get("zone") != "{closer_zone}":
        raise ValueError('Place must use zone="{closer_zone}".')


def _validate_identical_bt(xml_text: str) -> None:
    """
    Validate final IdenticalBT.xml.

    The final BT must be shared, instance-agnostic, and executable by all robots.
    """
    forbidden_tokens = [
        "ContributionCheck",
        "FindContributableCube",
        "ReturnHome",
        "SafetyCheck",
        "Instance_robot",
        "robot_",
        "R1",
        "R2",
        "R3",
        "R4",
        "R5",
        "R6",
        "R7",
        "R8",
        "R9",
        "zone=\"1\"",
        "zone=\"2\"",
        "zone=\"3\"",
        "zone=\"4\"",
        "zone=\"5\"",
        "zone=\"6\"",
        "zone=\"7\"",
        "zone=\"8\"",
        "zone=\"9\"",
        "zone=\"10\"",
        "zone=\"11\"",
        "zone=\"12\"",
        "zone=\"13\"",
        "zone=\"14\"",
        "zone=\"15\"",
        "zone=\"16\"",
    ]

    for token in forbidden_tokens:
        if token in xml_text:
            raise ValueError(f"Forbidden token found in IdenticalBT: {token}")

    root = ET.fromstring(xml_text)

    if root.tag != "root":
        raise ValueError("IdenticalBT root must be <root>.")

    behavior_tree = root.find("BehaviorTree")
    if behavior_tree is None:
        raise ValueError("Missing <BehaviorTree> element.")

    if behavior_tree.get("ID") != "IdenticalBT":
        raise ValueError('BehaviorTree ID must be "IdenticalBT".')

    required_tags = [
        "SelectContributableCube",
        "AllocationCheck",
        "Reach",
        "Pick",
        "Place",
    ]

    found_tags = [elem.tag for elem in root.iter()]

    for tag in required_tags:
        if tag not in found_tags:
            raise ValueError(f"Required node missing in IdenticalBT: <{tag}>")

    select_nodes = [elem for elem in root.iter() if elem.tag == "SelectContributableCube"]
    allocation_nodes = [elem for elem in root.iter() if elem.tag == "AllocationCheck"]
    reach_nodes = [elem for elem in root.iter() if elem.tag == "Reach"]
    pick_nodes = [elem for elem in root.iter() if elem.tag == "Pick"]
    place_nodes = [elem for elem in root.iter() if elem.tag == "Place"]

    if len(select_nodes) != 1:
        raise ValueError("IdenticalBT must contain exactly one SelectContributableCube.")

    if len(allocation_nodes) != 1:
        raise ValueError("IdenticalBT must contain exactly one AllocationCheck.")

    if len(reach_nodes) != 2:
        raise ValueError("IdenticalBT must contain exactly two Reach nodes.")

    if len(pick_nodes) != 1:
        raise ValueError("IdenticalBT must contain exactly one Pick node.")

    if len(place_nodes) != 1:
        raise ValueError("IdenticalBT must contain exactly one Place node.")

    if reach_nodes[0].get("zone") != "{cube_current_zone}":
        raise ValueError('First Reach must use zone="{cube_current_zone}".')

    if pick_nodes[0].get("cube") != "{target_cube}":
        raise ValueError('Pick must use cube="{target_cube}".')

    if reach_nodes[1].get("zone") != "{closer_zone}":
        raise ValueError('Second Reach must use zone="{closer_zone}".')

    if place_nodes[0].get("zone") != "{closer_zone}":
        raise ValueError('Place must use zone="{closer_zone}".')


# ---------------------------------------------------------------------
# Prompt builders
# ---------------------------------------------------------------------
def _build_problem_solving_prompt(instance_bts: str) -> str:
    return f"""
You are a Behavior Tree synthesis researcher.

You are given multiple instance-specific local Behavior Trees generated from
one concrete multi-robot cube relay problem.

Your task is to infer the generic problem-solving subtree from the examples.

Important:
- The input examples may contain concrete cube IDs.
- The input examples may contain concrete zone numbers.
- The input examples may contain robot-specific action sequences.
- You must not copy those concrete values into the output.
- You must infer the generic manipulation pattern behind the examples.

The output should be a generic ProblemSolvingBT subtree.

Do not include decentralized decision or coordination nodes.
Do not include:
- SelectContributableCube
- AllocationCheck
- ContributionCheck
- FindContributableCube
- ReturnHome
- SafetyCheck

Allowed leaf nodes:
- Reach
- Pick
- Place

Allowed composite nodes:
- Sequence
- Selector
- Fallback
- ReactiveSequence
- ReactiveFallback

Use only blackboard variables, not concrete instance values.

Available blackboard variables:
- cube_current_zone
- target_cube
- closer_zone

The generated subtree must be executable after a prior decision node has already
selected:
- which cube to manipulate,
- where the cube currently is,
- where it should be moved next.

Instance-specific local BT examples:

{instance_bts}

Output rules:
- Output XML only.
- Do not include markdown fences.
- Do not include explanations.
- Do not include comments.
- Do not wrap the output in <root> or <BehaviorTree>.
- The output root should be a BT composite node such as <Sequence>.
"""


def _build_identical_bt_prompt(problem_solving_bt: str) -> str:
    return f"""
You are a Behavior Tree synthesis researcher.

You are given a generic ProblemSolvingBT subtree that was inferred from
instance-specific local Behavior Tree examples.

ProblemSolvingBT:

{problem_solving_bt}

Now synthesize one shared IdenticalBT for decentralized multi-robot execution.

The IdenticalBT must be shared by all robots.
It must work through each robot's local blackboard and must not contain
instance-specific robot IDs, cube IDs, or zone IDs.

Predefined decentralized decision nodes available to you:
- SelectContributableCube
- AllocationCheck

Meaning of available decision nodes:
- SelectContributableCube:
  performs local contribution feasibility checking and selects a contributable cube.
  It writes target_cube, cube_current_zone, closer_zone, and next_move.
- AllocationCheck:
  resolves conflicts between neighboring robots using next_move candidates.

Available manipulation subtree:
- The given ProblemSolvingBT.

Allowed leaf nodes:
- SelectContributableCube
- AllocationCheck
- Reach
- Pick
- Place

Allowed composite nodes:
- Sequence
- Selector
- Fallback
- ReactiveSequence
- ReactiveFallback

Forbidden nodes:
- ContributionCheck
- FindContributableCube
- ReturnHome
- SafetyCheck

Forbidden content:
- hardcoded robot IDs
- hardcoded cube IDs
- hardcoded zone IDs
- instance-specific action sequences

The final IdenticalBT must:
- first decide whether the robot can contribute,
- then resolve allocation conflicts,
- then execute the generic ProblemSolvingBT.

Output rules:
- Output XML only.
- Do not include markdown fences.
- Do not include explanations.
- Do not include comments.
- The output must be a complete BehaviorTree.CPP style XML document with:
  <root BTCPP_format="4"> as the root element.
- The BehaviorTree ID must be "IdenticalBT".
"""


# ---------------------------------------------------------------------
# Step 1: Instance BTs -> ProblemSolvingBT
# ---------------------------------------------------------------------
def synthesize_problem_solving_bt(
    input_dir: str = BT_INPUT_DIR,
    output_path: str = PROBLEM_SOLVING_BT_FILE,
) -> None:
    """
    Instance-Specific Local BTs -> ProblemSolvingBT.xml

    Claude is required.
    """
    print("\n[BT SYNTHESIZER] Step 1: Instance BTs -> ProblemSolvingBT")

    instance_bts = _load_instance_bts(input_dir)
    prompt = _build_problem_solving_prompt(instance_bts)

    print("[BT SYNTHESIZER] Calling Claude API for ProblemSolvingBT.xml...")

    xml_text = _call_claude(prompt, max_tokens=4096)
    xml_text = _strip_xml_declaration(xml_text)

    _validate_problem_solving_bt(xml_text)

    _write_text(output_path, xml_text)

    print(f"[SAVED] {output_path}")


# ---------------------------------------------------------------------
# Step 2: ProblemSolvingBT + decision nodes -> IdenticalBT
# ---------------------------------------------------------------------
def synthesize_identical_bt(
    problem_solving_path: str = PROBLEM_SOLVING_BT_FILE,
    output_path: str = IDENTICAL_BT_FILE,
) -> None:
    """
    ProblemSolvingBT + SelectContributableCube + AllocationCheck
    -> IdenticalBT.xml

    Claude is required.
    """
    print("\n[BT SYNTHESIZER] Step 2: ProblemSolvingBT -> IdenticalBT")

    if not os.path.exists(problem_solving_path):
        raise FileNotFoundError(
            f"{problem_solving_path} does not exist. "
            "Run synthesize_problem_solving_bt() first."
        )

    problem_solving_bt = Path(problem_solving_path).read_text(
        encoding="utf-8"
    ).strip()

    _validate_problem_solving_bt(problem_solving_bt)

    prompt = _build_identical_bt_prompt(problem_solving_bt)

    print("[BT SYNTHESIZER] Calling Claude API for IdenticalBT.xml...")

    xml_text = _call_claude(prompt, max_tokens=4096)
    xml_text = _strip_xml_declaration(xml_text)

    _validate_identical_bt(xml_text)

    _write_text(output_path, xml_text)

    print(f"[SAVED] {output_path}")


# ---------------------------------------------------------------------
# Standalone execution
# ---------------------------------------------------------------------
if __name__ == "__main__":
    synthesize_problem_solving_bt()
    synthesize_identical_bt()