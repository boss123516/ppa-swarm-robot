"""
step1_ppa_pipeline.py
=====================

Step 1: A-2 only PPA pipeline.

Run:
    cd ppa-swarm-robot-bt
    python3 step1_ppa_pipeline.py

Selected direction
------------------
A-1 is removed from this Step 1 baseline.
A-2 is the only generated/validated version:
    - help request is treated as a normal task candidate
    - dummy/blocking object movement can appear as a CLEAR_ZONE task
    - no ResolveBlockingObject node is generated or validated

What this script checks:
    1. Build a sample TaskSpec.
    2. Generate/load a GlobalPlan.
    3. Generate A-2 instance BT XML files using ppa_bt_generator.py.
    4. Generate A-2 PPA_IdenticalBT.xml using ppa_bt_synthesizer.py.
    5. Validate XML parse and minimum A-2 node contracts.

No ROS, py_bt_ros, Ollama, or Claude API is used here.
"""

from __future__ import annotations

import json
import os
import shutil
import sys
import traceback
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Callable, Iterable


# ---------------------------------------------------------------------------
# Optional project imports
# ---------------------------------------------------------------------------

try:
    from astar_planner import generate_global_plan as _generate_global_plan
except Exception:
    _generate_global_plan = None


from ppa_bt_generator import (
    PPA_INSTANCE_BT_DIR,
    generate_ppa_instance_bt_files,
)

from ppa_bt_synthesizer import (
    synthesize_ppa_identical_bt,
    validate_ppa_identical_bt,
)


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------

TOTAL_ROBOTS = 9
GENERATED_TASK_SPEC_FILE = "step1_ppa_task_spec.json"
GENERATED_PLAN_FILE = "step1_ppa_global_plan.json"
PPA_IDENTICAL_BT_FILE = "PPA_IdenticalBT.xml"

# Old A-1/A-2 split outputs are removed at the start to avoid reading stale XML.
STALE_OUTPUT_PATHS = [
    "PPA_A1_IdenticalBT.xml",
    "PPA_A2_IdenticalBT.xml",
    "PPA-A1-Instance-Specific-Local-BTs",
    "PPA-A2-Instance-Specific-Local-BTs",
]


@dataclass(frozen=True)
class PipelineResult:
    task_spec_path: str
    global_plan_path: str
    instance_files: list[str]
    identical_file: str


# ---------------------------------------------------------------------------
# Sample input
# ---------------------------------------------------------------------------

def build_sample_task_spec() -> dict:
    """
    Sample TaskSpec for A-2 validation.

    C1 wants to move into zone 6.
    D1 starts at zone 6 and is represented as a dummy/blocking object.

    In A-2, D1 can become a normal CLEAR_ZONE task assigned to another robot.
    That is the intended selected direction.
    """

    return {
        "task_id": "step1_ppa_a2_sample",
        "grid": {
            "rows": 4,
            "cols": 4,
            "zones": list(range(1, 17)),
        },
        "robots": {
            "1": {"zone": 1},
            "2": {"zone": 2},
            "3": {"zone": 3},
            "4": {"zone": 5},
            "5": {"zone": 6},
            "6": {"zone": 7},
            "7": {"zone": 9},
            "8": {"zone": 10},
            "9": {"zone": 11},
        },
        "cubes": {
            "C1": {"from_zone": 1, "to_zone": 6, "type": "target"},
            "C2": {"from_zone": 4, "to_zone": 8, "type": "target"},
            "D1": {"from_zone": 6, "to_zone": 7, "type": "dummy"},
        },
        "goals": {
            "C1": 6,
            "C2": 8,
        },
    }


# ---------------------------------------------------------------------------
# GlobalPlan handling
# ---------------------------------------------------------------------------

def _normalize_task(cube_id: str, cube_info: dict) -> dict:
    task_type = "CLEAR_ZONE" if cube_info.get("type") == "dummy" else "MOVE_TARGET"
    return {
        "cube_id": str(cube_id),
        "from_zone": int(cube_info["from_zone"]),
        "to_zone": int(cube_info["to_zone"]),
        "task_type": task_type,
    }


def build_fallback_global_plan(task_spec: dict, *, total_robots: int = TOTAL_ROBOTS) -> dict:
    """
    Deterministic A-2 fallback planner.

    For the sample case:
        R1: C1 1 -> 6        MOVE_TARGET
        R2: D1 6 -> 7        CLEAR_ZONE
        R3: C2 4 -> 8        MOVE_TARGET

    This intentionally demonstrates the selected A-2 interpretation:
    the dummy/blocking object is moved as a normal task by a helper robot.
    """

    robot_plans = [
        {"robot_id": robot_id, "tasks": []}
        for robot_id in range(1, total_robots + 1)
    ]

    preferred_assignment = {
        "C1": 1,
        "D1": 2,
        "C2": 3,
    }

    cubes = task_spec.get("cubes", {})
    for index, (cube_id, cube_info) in enumerate(cubes.items()):
        robot_id = preferred_assignment.get(cube_id, (index % total_robots) + 1)
        robot_plans[robot_id - 1]["tasks"].append(_normalize_task(cube_id, cube_info))

    return {
        "planner": "step1_a2_fallback",
        "task_id": task_spec.get("task_id", "unknown_task"),
        "robot_plans": robot_plans,
        "reasoning": (
            "A-2 only: D1 is treated as a CLEAR_ZONE task. "
            "A helper robot moves D1 like a normal selected task; no A-1 self-resolution is used."
        ),
    }


def _is_valid_global_plan_shape(global_plan: object) -> bool:
    if not isinstance(global_plan, dict):
        return False

    robot_plans = global_plan.get("robot_plans")
    if not isinstance(robot_plans, list):
        return False

    for robot_plan in robot_plans:
        if not isinstance(robot_plan, dict):
            return False
        if "robot_id" not in robot_plan:
            return False
        if "tasks" not in robot_plan or not isinstance(robot_plan["tasks"], list):
            return False

        for task in robot_plan["tasks"]:
            if not isinstance(task, dict):
                return False
            for key in ("cube_id", "from_zone", "to_zone"):
                if key not in task:
                    return False

    return True


def _normalize_a2_global_plan(global_plan: dict, task_spec: dict) -> dict:
    """
    Make sure all tasks include an A-2 task_type field.
    Keeps external astar_planner output usable without changing its core logic.
    """

    cube_types = {
        str(cube_id): info.get("type", "target")
        for cube_id, info in task_spec.get("cubes", {}).items()
    }

    copied = json.loads(json.dumps(global_plan))
    copied["planner"] = str(copied.get("planner", "unknown_planner")) + "_a2_only"
    copied["task_id"] = copied.get("task_id", task_spec.get("task_id", "unknown_task"))

    for robot_plan in copied.get("robot_plans", []):
        for task in robot_plan.get("tasks", []):
            cube_id = str(task.get("cube_id"))
            if "task_type" not in task:
                task["task_type"] = "CLEAR_ZONE" if cube_types.get(cube_id) == "dummy" else "MOVE_TARGET"

    return copied


def generate_or_fallback_global_plan(task_spec: dict) -> dict:
    """
    Try project astar_planner first.
    Fall back to deterministic A-2 plan if needed.
    """

    if _generate_global_plan is None:
        print("[WARN] astar_planner.generate_global_plan not found. Using A-2 fallback plan.")
        return build_fallback_global_plan(task_spec)

    try:
        global_plan = _generate_global_plan(task_spec)
    except Exception:
        print("[WARN] astar_planner.generate_global_plan failed. Using A-2 fallback plan.")
        traceback.print_exc()
        return build_fallback_global_plan(task_spec)

    if not _is_valid_global_plan_shape(global_plan):
        print("[WARN] astar_planner returned unsupported GlobalPlan shape. Using A-2 fallback plan.")
        return build_fallback_global_plan(task_spec)

    return _normalize_a2_global_plan(global_plan, task_spec)


def save_json(data: dict, path: str) -> str:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    return path


# ---------------------------------------------------------------------------
# XML validation
# ---------------------------------------------------------------------------

def validate_xml_parse(path: str) -> bool:
    ET.parse(path)
    return True


def collect_xml_tags(path: str) -> set[str]:
    root = ET.parse(path).getroot()
    return {elem.tag for elem in root.iter()}


def collect_model_ids(path: str) -> set[str]:
    root = ET.parse(path).getroot()
    ids: set[str] = set()
    for elem in root.findall(".//TreeNodesModel/*"):
        node_id = elem.attrib.get("ID")
        if node_id:
            ids.add(node_id)
    return ids


def validate_instance_bt_file(path: str) -> bool:
    validate_xml_parse(path)

    tags = collect_xml_tags(path)
    model_ids = collect_model_ids(path)

    common_required = {
        "root",
        "BehaviorTree",
        "TreeNodesModel",
    }
    missing_common = sorted(common_required - tags)
    if missing_common:
        raise ValueError(f"{path}: missing required XML tags: {missing_common}")

    # Idle robot BT has only AlwaysSuccess.
    is_idle_bt = "AlwaysSuccess" in tags and "ItemAt" not in tags

    if not is_idle_bt:
        required_a2_tags = {
            "ItemAt",
            "ZoneFree",
            "PublishHelpRequest",
            "IsHolding",
            "RobotAt",
            "Reach",
            "Pick",
            "Place",
        }
        missing_a2 = sorted(required_a2_tags - tags)
        if missing_a2:
            raise ValueError(f"{path}: missing A-2 XML tags: {missing_a2}")

    if "ResolveBlockingObject" in tags or "ResolveBlockingObject" in model_ids:
        raise ValueError(f"{path}: A-2 only pipeline must not include ResolveBlockingObject")

    print(f"[INSTANCE VALID] {path}")
    return True


def validate_instance_bt_files(paths: list[str]) -> bool:
    for path in paths:
        validate_instance_bt_file(path)
    return True


# ---------------------------------------------------------------------------
# Cleanup
# ---------------------------------------------------------------------------

def cleanup_stale_outputs() -> None:
    for path in STALE_OUTPUT_PATHS:
        if os.path.isdir(path):
            shutil.rmtree(path)
            print(f"[CLEAN] removed stale dir: {path}")
        elif os.path.isfile(path):
            os.remove(path)
            print(f"[CLEAN] removed stale file: {path}")


# ---------------------------------------------------------------------------
# Pipeline
# ---------------------------------------------------------------------------

def _call_generator(
    generator: Callable[..., list[str]],
    global_plan: dict,
    *,
    output_dir: str,
) -> list[str]:
    try:
        files = generator(
            global_plan,
            output_dir=output_dir,
            total_robots=TOTAL_ROBOTS,
        )
    except TypeError:
        files = generator(global_plan)

    if not isinstance(files, list):
        raise TypeError(f"PPA generator must return list[str], got {type(files).__name__}")

    return files


def run_pipeline() -> PipelineResult:
    print("========== STEP 1 PPA A-2 PIPELINE START ==========")

    cleanup_stale_outputs()

    task_spec = build_sample_task_spec()
    task_spec_path = save_json(task_spec, GENERATED_TASK_SPEC_FILE)

    print("[TASK SPEC]")
    print(json.dumps(task_spec, ensure_ascii=False, indent=2))

    global_plan = generate_or_fallback_global_plan(task_spec)
    global_plan_path = save_json(global_plan, GENERATED_PLAN_FILE)

    print(f"[GLOBAL PLAN SAVED] {global_plan_path}")
    print(json.dumps(global_plan, ensure_ascii=False, indent=2))

    instance_files = _call_generator(
        generate_ppa_instance_bt_files,
        global_plan,
        output_dir=PPA_INSTANCE_BT_DIR,
    )
    validate_instance_bt_files(instance_files)

    identical_file = synthesize_ppa_identical_bt(PPA_IDENTICAL_BT_FILE, version="a2")
    validate_ppa_identical_bt(identical_file, version="a2")

    result = PipelineResult(
        task_spec_path=task_spec_path,
        global_plan_path=global_plan_path,
        instance_files=instance_files,
        identical_file=identical_file,
    )

    print("========== STEP 1 PPA A-2 PIPELINE DONE ==========")
    print("[SUMMARY]")
    print(f"  TaskSpec: {result.task_spec_path}")
    print(f"  GlobalPlan: {result.global_plan_path}")
    print(f"  Instance BT files: {len(result.instance_files)}")
    print(f"  IdenticalBT: {result.identical_file}")

    return result


if __name__ == "__main__":
    try:
        run_pipeline()
    except Exception:
        print("[STEP 1 PPA A-2 PIPELINE FAILED]", file=sys.stderr)
        traceback.print_exc()
        sys.exit(1)