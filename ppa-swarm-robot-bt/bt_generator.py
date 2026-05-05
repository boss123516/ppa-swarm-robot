"""
bt_generator.py
Global Plan JSON을 받아 Claude API를 한 번 호출하여
9개 로봇의 instance-specific BT XML 파일을 생성하는 모듈.
"""

from __future__ import annotations

import json
import os
import re
import xml.etree.ElementTree as ET
import anthropic

from config import ANTHROPIC_API_KEY, ADJACENT_ZONES

BT_OUTPUT_DIR = "Instance-Specific-Local-BTs"


def _build_bt_prompt(global_plan: dict, task_spec: dict) -> str:
    """
    Global Plan과 TaskSpec을 받아 Claude에게 보낼 프롬프트를 생성.
    9개 로봇 전부의 BT를 한 번에 요청.
    """
    cube_lines = []
    for cube_id, pos in task_spec["cubes"].items():
        cube_lines.append(
            f"  {cube_id}: from_zone={pos['from_zone']}, goal_zone={pos['to_zone']}"
        )
    cube_info = "\n".join(cube_lines)

    robot_task_lines = []
    for rp in global_plan["robot_plans"]:
        rid = rp["robot_id"]
        reachable = ADJACENT_ZONES.get(rid, [])

        if rp["tasks"]:
            tasks_str = ", ".join(
                f"{t['cube_id']}({t['from_zone']}→{t['to_zone']})"
                for t in rp["tasks"]
            )
        else:
            tasks_str = "no tasks (idle)"

        robot_task_lines.append(
            f"  R{rid} reachable_zones={reachable}: {tasks_str}"
        )

    robot_info = "\n".join(robot_task_lines)

    return f"""You are a Behaviour Tree generator for a multi-robot cube relay system.

## Task Description
9 robot arms are fixed on a 4x4 grid (zones 1~16).
Each robot can only pick and place cubes within its reachable zones.
Robots relay cubes to their goal zones by passing them through intermediate zones.

## Grid Layout
zone  1 | zone  2 | zone  3 | zone  4
zone  5 | zone  6 | zone  7 | zone  8
zone  9 | zone 10 | zone 11 | zone 12
zone 13 | zone 14 | zone 15 | zone 16

## Robot Capabilities
- Sensing: Detect cube positions and IDs within reachable zones
- Actions:
  - Reach(zone): move arm to a zone
  - Pick(cube_id): pick up a cube
  - Place(zone): place a cube at a zone
  - ReturnHome(): return the arm to the home pose after placing

## Cube State
{cube_info}

## Global Plan (robot-wise task assignments)
{robot_info}

## Request
Generate a Behaviour Tree XML for EACH of the 9 robots (R1~R9).
Each BT represents that robot's LOCAL actions to execute its assigned tasks.
For idle robots (no tasks), generate an empty idle BT.

## BT Node Types
- Sequence: executes children left to right, fails if any child fails
- IsCubeAt(zone, cube_id): condition — checks if cube is at zone
- Reach(zone): action — move arm to zone
- Pick(cube_id): action — pick up cube
- Place(zone): action — place cube at zone
- ReturnHome: action — return arm to home pose after Place
- Idle: action — do nothing

## Important Rule
Every task sequence that contains <Place .../> MUST immediately end with <ReturnHome/>.
Do not omit <ReturnHome/>.
ReturnHome is mandatory because the robot must move back to home before the next robot starts its action.

Correct task sequence:
<Sequence>
  <IsCubeAt zone="1" cube="C1"/>
  <Reach zone="1"/>
  <Pick cube="C1"/>
  <Reach zone="6"/>
  <Place zone="6"/>
  <ReturnHome/>
</Sequence>

Wrong task sequence:
<Sequence>
  <IsCubeAt zone="1" cube="C1"/>
  <Reach zone="1"/>
  <Pick cube="C1"/>
  <Reach zone="6"/>
  <Place zone="6"/>
</Sequence>

## Output Format Rules
- Output ALL 9 robots in one response
- Use this exact XML format for each robot:
<Robot id="1">
<BehaviorTree>
  <Sequence>
    <IsCubeAt zone="1" cube="C1"/>
    <Reach zone="1"/>
    <Pick cube="C1"/>
    <Reach zone="6"/>
    <Place zone="6"/>
    <ReturnHome/>
  </Sequence>
</BehaviorTree>
</Robot>
- For robots with multiple tasks, wrap in a Sequence of Sequences.
- Each inner task Sequence must end with <ReturnHome/>.
- For idle robots:
<Robot id="4">
<BehaviorTree>
  <Idle/>
</BehaviorTree>
</Robot>
- Output XML only. No explanation. No markdown fences.
"""


def _parse_robot_xmls(raw_output: str) -> dict[int, str]:
    """
    Claude 출력에서 로봇별 XML 블록을 추출.
    반환: { robot_id: xml_string }
    """
    raw_output = re.sub(r"^```xml\s*|```\s*$", "", raw_output.strip(), flags=re.MULTILINE)

    pattern = r'<Robot id="(\d+)">(.*?)</Robot>'
    matches = re.findall(pattern, raw_output, re.DOTALL)

    result = {}
    for robot_id_str, bt_content in matches:
        robot_id = int(robot_id_str)
        xml = f'<Robot id="{robot_id}">{bt_content}</Robot>'
        result[robot_id] = xml.strip()

    return result


def _indent_xml(elem: ET.Element, level: int = 0) -> None:
    """
    ElementTree XML pretty-print용 indentation.
    """
    indent = "\n" + level * "  "

    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = indent + "  "

        for child in elem:
            _indent_xml(child, level + 1)

        if not child.tail or not child.tail.strip():
            child.tail = indent

    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = indent


def _force_return_home_after_place(xml_content: str) -> str:
    """
    LLM이 ReturnHome을 빼먹어도 모든 <Place/> 뒤에 <ReturnHome/>을 강제로 추가한다.

    목적:
        Instance-Specific BT 단계부터 Place 이후 Home 복귀가 명시되도록 보장.
    """
    try:
        root = ET.fromstring(xml_content)
    except ET.ParseError as e:
        print(f"[WARNING] XML parse 실패, ReturnHome 후처리 생략: {e}")
        return xml_content

    def process(parent: ET.Element) -> None:
        children = list(parent)
        new_children = []

        for child in children:
            new_children.append(child)

            # child 내부도 먼저 처리
            process(child)

            if child.tag == "Place":
                # 이미 바로 다음 노드가 ReturnHome이면 중복 추가하지 않음
                idx = children.index(child)
                next_child = children[idx + 1] if idx + 1 < len(children) else None

                if next_child is None or next_child.tag != "ReturnHome":
                    return_home = ET.Element("ReturnHome")
                    new_children.append(return_home)

        if len(new_children) != len(children):
            parent[:] = new_children

    process(root)
    _indent_xml(root)

    return ET.tostring(root, encoding="unicode")


def generate_bt_files(global_plan: dict, task_spec: dict) -> None:
    """
    Global Plan을 받아 Claude API 한 번 호출 후
    9개 로봇의 BT XML 파일을 Instance-Specific-Local-BTs/ 폴더에 저장.
    """
    os.makedirs(BT_OUTPUT_DIR, exist_ok=True)

    print("\n[BT GENERATOR] Claude API 호출 중...")
    prompt = _build_bt_prompt(global_plan, task_spec)

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)
    response = client.messages.create(
        model="claude-sonnet-4-20250514",
        max_tokens=4096,
        messages=[{"role": "user", "content": prompt}],
    )

    raw_output = response.content[0].text
    robot_xmls = _parse_robot_xmls(raw_output)

    for robot_id in range(1, 10):
        filename = os.path.join(BT_OUTPUT_DIR, f"Instance_robot_{robot_id}.xml")

        xml_content = robot_xmls.get(
            robot_id,
            f'<Robot id="{robot_id}"><BehaviorTree><Idle/></BehaviorTree></Robot>',
        )

        xml_content = _force_return_home_after_place(xml_content)

        with open(filename, "w", encoding="utf-8") as f:
            f.write('<?xml version="1.0"?>\n')
            f.write(xml_content)

        print(f"[SAVED] {filename}")

    print(f"\n[DONE] {len(robot_xmls)}개 BT XML 파일 생성 완료 → {BT_OUTPUT_DIR}/")