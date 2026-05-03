"""
bt_synthesizer.py
================
2-step BT 합성 모듈.

[Step 1] synthesize_problem_solving_bt()
    Instance-Specific-Local-BTs 9개 → ProblemSolvingBT.xml (subtree)

[Step 2] synthesize_identical_bt()
    ContributionCheck + AllocationCheck + ProblemSolvingBT.xml
    → IdenticalBT.xml (완성된 instance-agnostic BT)

[빌드] build_all_identical_bts(cube_cache, planned_moves_cache)
    IdenticalBT.xml → 9대 로봇용 py_trees 객체 (각 노드에 캐시 주입)

주의:
    현재 py_bt_ros 실행 경로에서는 IdenticalBT.xml을
    py_bt_ros/scenarios/swarm_robot/default_bt.xml로 export해서 사용한다.

    AllocationCheck와 ReturnHome은
    py_bt_ros/scenarios/swarm_robot/bt_nodes.py 안의
    class AllocationCheck(Node), class ReturnHome(Node)가 실제 실행한다.
"""

from __future__ import annotations

import os
import re
import xml.etree.ElementTree as ET

import anthropic
import py_trees

from config import ANTHROPIC_API_KEY
from contribution_check import (
    make_contribution_check,
    IsAnyCubeInMyReachableZones,
    HasCubeNotAtGoal,
    CanMoveTowardGoal,
)

# NOTE:
# 이전 py_trees 기반 로컬 빌더 호환용.
# 실제 py_bt_ros 실행에서는 AllocationCheck / ReturnHome XML tag가
# py_bt_ros/scenarios/swarm_robot/bt_nodes.py로 연결된다.
try:
    from allocation_check import make_allocation_check
except ImportError:
    make_allocation_check = None

try:
    from safety_check import make_safety_check
except ImportError:
    make_safety_check = None

try:
    from bt_nodes import FindContributableCube, Reach, Pick, Place, ReturnHome
except ImportError:
    from bt_nodes import FindContributableCube, Reach, Pick, Place
    ReturnHome = None

from state_cache import CubeStateCache, PlannedMovesCache


BT_INPUT_DIR = "Instance-Specific-Local-BTs"
PROBLEM_SOLVING_BT_FILE = "ProblemSolvingBT.xml"
IDENTICAL_BT_FILE = "IdenticalBT.xml"


# =======================================================================
# Step 1: ProblemSolvingBT 합성
# =======================================================================
def _load_demonstrations() -> str:
    demos = []

    for robot_id in range(1, 10):
        filepath = os.path.join(BT_INPUT_DIR, f"Instance_robot_{robot_id}.xml")

        if not os.path.exists(filepath):
            print(f"[WARNING] {filepath} 없음, 스킵")
            continue

        with open(filepath, "r", encoding="utf-8") as f:
            content = f.read().strip()

        demos.append(f"--- R{robot_id} ---\n{content}")

    return "\n\n".join(demos)


def _build_problem_solving_prompt(demonstrations: str) -> str:
    return f"""You are a Behaviour Tree synthesizer for a multi-robot cube relay system.

## Task Description
9 robot arms are fixed on a 4x4 grid (zones 1~16).
Each robot can only pick and place cubes within its reachable zones.
Robots relay cubes toward their goal zones by passing them through intermediate zones.

## Grid Layout
zone  1 | zone  2 | zone  3 | zone  4
zone  5 | zone  6 | zone  7 | zone  8
zone  9 | zone 10 | zone 11 | zone 12
zone 13 | zone 14 | zone 15 | zone 16

## Robot Capabilities
- Sensing: Detect cube positions and IDs within reachable zones
- Actions: Reach(zone), Pick(cube_id), Place(zone), ReturnHome()

## ContributionCheck Definition
Each robot evaluates ContributionCheck before acting.
ContributionCheck = SUCCESS only if ALL of the following are true:
1. IsAnyCubeInMyReachableZones: at least one cube is within the robot's reachable zones
2. HasCubeNotAtGoal: that cube has not yet reached its goal zone
3. CanMoveTowardGoal: the robot can move that cube to a zone closer to the goal

If ContributionCheck = FAILURE, the robot stays idle.

## Demonstrations (Instance-Specific Local BTs)
These are the BTs generated for each robot for ONE specific problem instance.
Each robot has a different BT because the tasks are different per robot.

{demonstrations}

## Request
Analyze the demonstrations above and generate a SINGLE instance-agnostic ProblemSolvingBT.

This BT must:
- Work for ANY robot on ANY grid configuration
- NOT use hardcoded zone numbers or cube IDs
- Use local sensing information instead:
  - my_reachable_zones: list of zones this robot can reach
  - cubes_in_range: cubes currently in my reachable zones
  - cube_goal: goal zone of each cube
  - cube_current_zone: the current zone of the selected cube
  - closer_zone: the zone in my_reachable_zones that is closer to cube_goal
- Represent the action subtree that executes AFTER ContributionCheck = SUCCESS
- Be expressed as a Sequence of:
  find the relevant cube → reach current cube zone → pick it → reach closer zone → place it → return home

## Output Format
- Output XML only
- No markdown fences
- No explanation
- Use this exact structure:

<ProblemSolvingBT>
  <Sequence>
    <FindContributableCube/>
    <Reach zone="{{cube_current_zone}}"/>
    <Pick cube="{{target_cube}}"/>
    <Reach zone="{{closer_zone}}"/>
    <Place zone="{{closer_zone}}"/>
    <ReturnHome/>
  </Sequence>
</ProblemSolvingBT>

Parameterize all node arguments using local sensing variables, not hardcoded values.
"""


def synthesize_problem_solving_bt() -> None:
    """[Step 1] Instance BT 9개 → ProblemSolvingBT.xml"""
    print("\n[BT SYNTHESIZER] Step 1: ProblemSolvingBT 합성 시작")
    print("[BT SYNTHESIZER] demonstrations 로드 중...")

    demonstrations = _load_demonstrations()

    if not demonstrations:
        print("[ERROR] demonstrations 없음. Instance-Specific-Local-BTs 먼저 생성하세요.")
        return

    print("[BT SYNTHESIZER] Claude API 호출 중...")
    prompt = _build_problem_solving_prompt(demonstrations)

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)
    response = client.messages.create(
        model="claude-sonnet-4-20250514",
        max_tokens=2048,
        messages=[{"role": "user", "content": prompt}],
    )

    raw_output = response.content[0].text.strip()
    raw_output = re.sub(r'^```xml\s*|```\s*$', '', raw_output, flags=re.MULTILINE).strip()
    raw_output = _force_identical_bt_contract(raw_output, require_allocation=False)

    with open(PROBLEM_SOLVING_BT_FILE, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write(raw_output)

    print(f"[SAVED] {PROBLEM_SOLVING_BT_FILE}")


# =======================================================================
# Step 2: IdenticalBT 합성
# =======================================================================
def _load_problem_solving_bt() -> str:
    if not os.path.exists(PROBLEM_SOLVING_BT_FILE):
        return ""

    with open(PROBLEM_SOLVING_BT_FILE, "r", encoding="utf-8") as f:
        return f.read().strip()


def _build_identical_bt_prompt(problem_solving_bt: str) -> str:
    return f"""You are a Behaviour Tree composer for a multi-robot cube relay system.

## Goal
Compose a complete IdenticalBT by combining three pre-defined components:
1. ContributionCheck (pre-defined)
2. AllocationCheck (pre-defined)
3. ProblemSolvingBT (provided below)

The IdenticalBT will be ticked once per robot per cycle.
You must follow the required operational order exactly.

## Component 1: ContributionCheck (pre-defined)
Returns SUCCESS only if the robot can meaningfully contribute this tick.

In the output XML, use it as a single leaf tag:
<ContributionCheck/>

## Component 2: AllocationCheck (pre-defined)
AllocationCheck resolves conflicts between robots using ROS topic based next_move candidates.

Each robot publishes its intended candidate move as:
/robot_i/next_move

The candidate move contains:
- robot_id
- target_cube
- current_zone
- closer_zone
- cost

AllocationCheck compares neighboring robots' next_move candidates.
A conflict exists if robots target:
1. the same target_cube, OR
2. the same current_zone, OR
3. the same closer_zone.

Temporary allocation policy:
- The robot with the lowest robot_id wins the allocation.
- Winner returns SUCCESS and may execute Pick/Place.
- Losers return RUNNING and wait until the winner clears its next_move.

In the output XML, use it as a single leaf tag:
<AllocationCheck/>

IMPORTANT:
- Do NOT use <SafetyCheck/>.
- SafetyCheck is deprecated.
- AllocationCheck MUST run after FindContributableCube,
  because FindContributableCube populates target_cube, cube_current_zone, and closer_zone.
- ReturnHome MUST run after Place.
- ReturnHome is responsible for clearing next_move only after the robot has returned home.

## Component 3: ProblemSolvingBT
This is the subtree that executes the actual cube manipulation actions.

{problem_solving_bt}

## Request
Combine the components into a single IdenticalBT.

Required operational order:
1. ContributionCheck
2. FindContributableCube
3. AllocationCheck
4. Reach cube_current_zone
5. Pick target_cube
6. Reach closer_zone
7. Place closer_zone
8. ReturnHome

## Output Format
- Output XML only
- No markdown fences
- No explanation
- Wrap everything in <IdenticalBT>...</IdenticalBT>
- Use ContributionCheck and AllocationCheck as single leaf tags
- Inline the ProblemSolvingBT contents
- Available composite tags: <Sequence>, <Selector>
- Available leaf tags:
  <ContributionCheck/>
  <FindContributableCube/>
  <AllocationCheck/>
  <Reach zone="..."/>
  <Pick cube="..."/>
  <Place zone="..."/>
  <ReturnHome/>

The final XML should look exactly like this:

<IdenticalBT>
  <Sequence>
    <ContributionCheck/>
    <FindContributableCube/>
    <AllocationCheck/>
    <Reach zone="{{cube_current_zone}}"/>
    <Pick cube="{{target_cube}}"/>
    <Reach zone="{{closer_zone}}"/>
    <Place zone="{{closer_zone}}"/>
    <ReturnHome/>
  </Sequence>
</IdenticalBT>
"""


def _force_identical_bt_contract(xml_text: str, require_allocation: bool = True) -> str:
    """
    LLM 출력 보정:
    1. SafetyCheck를 AllocationCheck로 강제 치환
    2. Place 뒤에 ReturnHome이 없으면 추가
    """
    xml_text = xml_text.replace("<SafetyCheck/>", "<AllocationCheck/>")
    xml_text = xml_text.replace("<SafetyCheck />", "<AllocationCheck/>")
    xml_text = xml_text.replace("<SafetyCheck></SafetyCheck>", "<AllocationCheck/>")

    if "<ReturnHome" not in xml_text:
        place_patterns = [
            '<Place zone="{closer_zone}"/>',
            '<Place zone="{{closer_zone}}"/>',
            '<Place zone="closer_zone"/>',
            '<Place/>',
        ]

        for pattern in place_patterns:
            if pattern in xml_text:
                xml_text = xml_text.replace(
                    pattern,
                    f"{pattern}\n    <ReturnHome/>",
                    1,
                )
                break

    if require_allocation and "<AllocationCheck" not in xml_text:
        if "<FindContributableCube/>" in xml_text:
            xml_text = xml_text.replace(
                "<FindContributableCube/>",
                "<FindContributableCube/>\n    <AllocationCheck/>",
                1,
            )

    return xml_text


def synthesize_identical_bt() -> None:
    """[Step 2] ContributionCheck + AllocationCheck + ProblemSolvingBT → IdenticalBT.xml"""
    print("\n[BT SYNTHESIZER] Step 2: IdenticalBT 합성 시작")

    problem_solving_bt = _load_problem_solving_bt()

    if not problem_solving_bt:
        print(f"[ERROR] {PROBLEM_SOLVING_BT_FILE} 없음. Step 1 먼저 실행하세요.")
        return

    print("[BT SYNTHESIZER] Claude API 호출 중...")
    prompt = _build_identical_bt_prompt(problem_solving_bt)

    client = anthropic.Anthropic(api_key=ANTHROPIC_API_KEY)
    response = client.messages.create(
        model="claude-sonnet-4-20250514",
        max_tokens=2048,
        messages=[{"role": "user", "content": prompt}],
    )

    raw_output = response.content[0].text.strip()
    raw_output = re.sub(r'^```xml\s*|```\s*$', '', raw_output, flags=re.MULTILINE).strip()
    raw_output = _force_identical_bt_contract(raw_output, require_allocation=True)

    with open(IDENTICAL_BT_FILE, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write(raw_output)

    print(f"[SAVED] {IDENTICAL_BT_FILE}")


# =======================================================================
# IdenticalBT.xml → py_trees 객체 빌드
# =======================================================================
_REACH_CURRENT_ALIASES = {
    "cube_current_zone",
    "current_cube_zone",
    "target_cube_zone",
    "target_zone",
    "source_zone",
    "cube_zone",
    "current_zone",
}

_REACH_CLOSER_ALIASES = {
    "closer_zone",
    "next_zone",
    "target_closer_zone",
    "goal_direction_zone",
    "handoff_zone",
    "place_zone",
}


def _parse_reach_target(zone_attr: str) -> str:
    """
    LLM이 생성한 Reach zone 파라미터를
    bt_nodes.Reach가 읽을 Blackboard key로 정규화한다.
    """
    raw = (zone_attr or "").strip()
    key = raw.replace("{", "").replace("}", "").strip()

    if key in _REACH_CURRENT_ALIASES:
        return "cube_current_zone"

    if key in _REACH_CLOSER_ALIASES:
        return "closer_zone"

    raise ValueError(f"알 수 없는 Reach 파라미터: {zone_attr}")


class _ReturnHomeFallback(py_trees.behaviour.Behaviour):
    """
    구버전 py_trees 빌더에서 ReturnHome 클래스가 없을 때 쓰는 fallback.
    실제 py_bt_ros 실행에는 영향 없음.
    """

    def __init__(self, robot_id: int):
        super().__init__(name=f"ReturnHomeFallback(R{robot_id})")
        self.robot_id = robot_id

    def update(self) -> py_trees.common.Status:
        self.feedback_message = "ReturnHome fallback success"
        return py_trees.common.Status.SUCCESS


def _parse_node(
    elem: ET.Element,
    robot_id: int,
    cube_cache: CubeStateCache,
    planned_moves_cache: PlannedMovesCache,
) -> py_trees.behaviour.Behaviour | None:
    """
    XML element를 py_trees 노드로 변환한다.
    이 함수는 구버전 py_trees 빌더 호환용이다.
    실제 py_bt_ros 실행은 default_bt.xml을 py_bt_ros가 직접 읽는다.
    """
    tag = elem.tag

    # LLM이 과거 이름을 뱉었을 경우 호환 처리
    if tag == "SafetyCheck":
        tag = "AllocationCheck"

    # Composite 노드
    if tag == "Sequence":
        node = py_trees.composites.Sequence(
            name=f"Sequence(R{robot_id})",
            memory=True,
        )
        for child in elem:
            child_node = _parse_node(child, robot_id, cube_cache, planned_moves_cache)
            if child_node is not None:
                node.add_child(child_node)
        return node

    if tag == "Selector":
        node = py_trees.composites.Selector(
            name=f"Selector(R{robot_id})",
            memory=False,
        )
        for child in elem:
            child_node = _parse_node(child, robot_id, cube_cache, planned_moves_cache)
            if child_node is not None:
                node.add_child(child_node)
        return node

    # Pre-defined 컴포넌트
    if tag == "ContributionCheck":
        return make_contribution_check(robot_id, cube_cache)

    if tag == "AllocationCheck":
        if make_allocation_check is not None:
            return make_allocation_check(robot_id, planned_moves_cache)

        if make_safety_check is not None:
            print(
                "[WARNING] allocation_check.py 없음. "
                "구버전 py_trees 빌더에서는 make_safety_check로 fallback합니다. "
                "py_bt_ros 실행에는 영향 없음."
            )
            return make_safety_check(robot_id, planned_moves_cache)

        raise ImportError(
            "AllocationCheck를 빌드할 수 없습니다. "
            "allocation_check.py 또는 safety_check.py가 필요합니다."
        )

    # ProblemSolvingBT 노드들
    if tag == "FindContributableCube":
        return FindContributableCube(robot_id, cube_cache, planned_moves_cache)

    if tag == "Reach":
        target = _parse_reach_target(elem.get("zone", ""))
        return Reach(robot_id, target=target)

    if tag == "Pick":
        return Pick(robot_id)

    if tag == "Place":
        return Place(robot_id)

    if tag == "ReturnHome":
        if ReturnHome is not None:
            return ReturnHome(robot_id)
        return _ReturnHomeFallback(robot_id)

    # ContributionCheck 풀어쓴 경우
    if tag == "IsAnyCubeInMyReachableZones":
        return IsAnyCubeInMyReachableZones(robot_id, cube_cache)

    if tag == "HasCubeNotAtGoal":
        return HasCubeNotAtGoal(robot_id, cube_cache)

    if tag == "CanMoveTowardGoal":
        return CanMoveTowardGoal(robot_id, cube_cache)

    # Wrapper 태그
    children_nodes = []
    for child in elem:
        child_node = _parse_node(child, robot_id, cube_cache, planned_moves_cache)
        if child_node is not None:
            children_nodes.append(child_node)

    if len(children_nodes) == 0:
        print(f"[WARNING] 알 수 없는 빈 태그 무시: <{tag}/>")
        return None

    if len(children_nodes) == 1:
        return children_nodes[0]

    wrap = py_trees.composites.Sequence(
        name=f"{tag}(R{robot_id})",
        memory=True,
    )
    wrap.add_children(children_nodes)
    return wrap


def build_identical_bt(
    robot_id: int,
    cube_cache: CubeStateCache,
    planned_moves_cache: PlannedMovesCache,
    xml_path: str = IDENTICAL_BT_FILE,
) -> py_trees.behaviour.Behaviour:
    """IdenticalBT.xml을 파싱해 R{robot_id}의 BT 객체 생성."""
    with open(xml_path, "r", encoding="utf-8") as f:
        content = f.read()

    content = re.sub(r'<\?xml[^?]*\?>\s*', '', content)
    content = _force_identical_bt_contract(content, require_allocation=True)

    root = ET.fromstring(content)
    bt = _parse_node(root, robot_id, cube_cache, planned_moves_cache)

    if bt is None:
        raise ValueError(f"{xml_path} 파싱 결과가 비어있음")

    bt.name = f"IdenticalBT(R{robot_id})"
    return bt


def build_all_identical_bts(
    cube_cache: CubeStateCache,
    planned_moves_cache: PlannedMovesCache,
    xml_path: str = IDENTICAL_BT_FILE,
) -> dict[int, py_trees.behaviour.Behaviour]:
    """9대 로봇 모두의 Identical BT를 생성해 반환."""
    print(f"\n[BT SYNTHESIZER] {xml_path} 로드 중...")

    bts = {}
    for robot_id in range(1, 10):
        bts[robot_id] = build_identical_bt(
            robot_id,
            cube_cache,
            planned_moves_cache,
            xml_path,
        )

    print("[BT SYNTHESIZER] 9대 Identical BT 빌드 완료")
    return bts


# =======================================================================
# 단독 실행: Step 1 + Step 2 합성만 수행
# =======================================================================
if __name__ == "__main__":
    synthesize_problem_solving_bt()
    synthesize_identical_bt()