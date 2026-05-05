"""
ppa_bt_generator.py
===================

A-2 only PPA-style instance BT generator.

Selected direction
------------------
A-2 Help-request-as-task:
    - If closer_zone is free, continue normally.
    - If closer_zone is blocked, publish a help request.
    - The blocking object is handled as another normal task by SelectContributableTask
      in the IdenticalBT/runtime layer.
    - No A-1 / ResolveBlockingObject logic remains here.

Generated subtree
-----------------
PPA_MoveCubeToCloserZone_A2
├── ItemAt(target_cube, closer_zone)
└── SatisfyPreconditionsAndMove
    ├── EnsureCloserZonePlaceable
    │   ├── ZoneFree(closer_zone)
    │   └── PublishHelpRequest(robot_id, closer_zone)
    ├── EnsureCubeIsHeld
    ├── EnsureRobotAtCloserZone
    └── Place
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from xml.dom import minidom


PPA_INSTANCE_BT_DIR = "PPA-Instance-Specific-Local-BTs"
PPA_A2_INSTANCE_BT_DIR = PPA_INSTANCE_BT_DIR


# ---------------------------------------------------------------------------
# XML helpers
# ---------------------------------------------------------------------------

def _pretty_xml(root: ET.Element) -> str:
    rough = ET.tostring(root, encoding="utf-8")
    parsed = minidom.parseString(rough)
    return parsed.toprettyxml(indent="  ")


def _leaf(tag: str, **attrs: object) -> ET.Element:
    return ET.Element(tag, {k: str(v) for k, v in attrs.items() if v is not None})


def _append(parent: ET.Element, child: ET.Element) -> ET.Element:
    parent.append(child)
    return child


def _add_node_model(
    parent: ET.Element,
    kind: str,
    node_id: str,
    ports: list[str] | None = None,
) -> None:
    node = ET.SubElement(parent, kind, {"ID": node_id})
    for port in ports or []:
        ET.SubElement(node, "input_port", {"name": port, "type": "std::string"})


def _append_groot2_tree_nodes_model(root: ET.Element) -> None:
    model = ET.SubElement(root, "TreeNodesModel")

    # Conditions
    _add_node_model(model, "Condition", "ItemAt", ["cube", "zone"])
    _add_node_model(model, "Condition", "IsHolding", ["robot", "cube"])
    _add_node_model(model, "Condition", "RobotAt", ["robot", "zone"])
    _add_node_model(model, "Condition", "ZoneFree", ["zone"])

    # Actions
    _add_node_model(model, "Action", "Reach", ["zone"])
    _add_node_model(model, "Action", "Pick", ["cube"])
    _add_node_model(model, "Action", "Place", ["cube", "zone"])
    _add_node_model(model, "Action", "PublishHelpRequest", ["robot", "zone"])
    _add_node_model(model, "Action", "AlwaysSuccess", ["name"])


def _wrap_as_groot2_bt(subtree: ET.Element, *, tree_id: str) -> ET.Element:
    root = ET.Element(
        "root",
        {
            "BTCPP_format": "4",
            "main_tree_to_execute": tree_id,
        },
    )

    behavior_tree = ET.SubElement(root, "BehaviorTree", {"ID": tree_id})
    behavior_tree.append(subtree)

    _append_groot2_tree_nodes_model(root)
    return root


# ---------------------------------------------------------------------------
# A-2 instance subtree builder
# ---------------------------------------------------------------------------

def build_ppa_move_subtree(
    *,
    robot_id: int | str,
    cube_id: str,
    from_zone: int | str,
    closer_zone: int | str,
) -> ET.Element:
    """
    Build one A-2 PPA-style cube move subtree.

    Note:
        A-2 does not use ResolveBlockingObject.
        If closer_zone is blocked, PublishHelpRequest is executed and the robot
        continues toward holding/moving its selected cube. Final safety must be
        handled by Place or the runtime action layer.
    """

    root = ET.Element("ReactiveFallback", {"name": "PPA_MoveCubeToCloserZone_A2"})

    # Post-condition: already done.
    root.append(_leaf("ItemAt", cube=cube_id, zone=closer_zone))

    sequence = _append(root, ET.Element("ReactiveSequence", {"name": "SatisfyPreconditionsAndMove"}))

    # 1. A-2 closer_zone precondition check.
    ensure_placeable = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCloserZonePlaceable"}))
    ensure_placeable.append(_leaf("ZoneFree", zone=closer_zone))
    ensure_placeable.append(_leaf("PublishHelpRequest", robot=robot_id, zone=closer_zone))

    # 2. Ensure selected cube is held.
    ensure_holding = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCubeIsHeld"}))
    ensure_holding.append(_leaf("IsHolding", robot=robot_id, cube=cube_id))

    pick_sequence = _append(ensure_holding, ET.Element("ReactiveSequence", {"name": "PickTargetCube"}))

    ensure_at_cube = _append(pick_sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCubeZone"}))
    ensure_at_cube.append(_leaf("RobotAt", robot=robot_id, zone=from_zone))
    ensure_at_cube.append(_leaf("Reach", zone=from_zone))

    pick_sequence.append(_leaf("Pick", cube=cube_id))

    # 3. Move to closer zone.
    ensure_at_closer = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCloserZone"}))
    ensure_at_closer.append(_leaf("RobotAt", robot=robot_id, zone=closer_zone))
    ensure_at_closer.append(_leaf("Reach", zone=closer_zone))

    # 4. Place. Implementation should do a final zone-free safety check.
    sequence.append(_leaf("Place", cube=cube_id, zone=closer_zone))

    return root


# Backward-compatible name for older code.
build_ppa_a2_move_subtree = build_ppa_move_subtree


def build_ppa_instance_bt(robot_id: int, tasks: list[dict]) -> ET.Element:
    tree_id = f"PPA_Instance_robot_{robot_id}"

    if not tasks:
        return _wrap_as_groot2_bt(_leaf("AlwaysSuccess", name="Idle"), tree_id=tree_id)

    if len(tasks) == 1:
        task = tasks[0]
        subtree = build_ppa_move_subtree(
            robot_id=robot_id,
            cube_id=str(task["cube_id"]),
            from_zone=task["from_zone"],
            closer_zone=task["to_zone"],
        )
        return _wrap_as_groot2_bt(subtree, tree_id=tree_id)

    sequence = ET.Element("Sequence", {"name": f"R{robot_id}_PPA_InstanceTasks"})

    for task in tasks:
        sequence.append(
            build_ppa_move_subtree(
                robot_id=robot_id,
                cube_id=str(task["cube_id"]),
                from_zone=task["from_zone"],
                closer_zone=task["to_zone"],
            )
        )

    return _wrap_as_groot2_bt(sequence, tree_id=tree_id)


# Backward-compatible name for older code.
build_ppa_a2_instance_bt = build_ppa_instance_bt


def generate_ppa_instance_bt_files(
    global_plan: dict,
    *,
    output_dir: str = PPA_INSTANCE_BT_DIR,
    total_robots: int = 9,
) -> list[str]:
    """
    Generate A-2 instance BT XML files for all robots.

    Expected GlobalPlan shape:
        {
          "robot_plans": [
            {"robot_id": 1, "tasks": [{"cube_id": "C1", "from_zone": 1, "to_zone": 6}]},
            ...
          ]
        }

    Help tasks such as CLEAR_ZONE can be included in the same task list.
    The generator does not need separate dummy/helper-specific actions.
    """

    os.makedirs(output_dir, exist_ok=True)

    tasks_by_robot: dict[int, list[dict]] = {
        robot_id: [] for robot_id in range(1, total_robots + 1)
    }

    for robot_plan in global_plan.get("robot_plans", []):
        robot_id = int(robot_plan["robot_id"])
        tasks_by_robot.setdefault(robot_id, []).extend(robot_plan.get("tasks", []))

    saved_files: list[str] = []

    for robot_id in range(1, total_robots + 1):
        root = build_ppa_instance_bt(robot_id, tasks_by_robot.get(robot_id, []))
        xml_text = _pretty_xml(root)

        path = os.path.join(output_dir, f"PPA_Instance_robot_{robot_id}.xml")
        with open(path, "w", encoding="utf-8") as f:
            f.write(xml_text)

        saved_files.append(path)
        print(f"[PPA A2 INSTANCE SAVED] {path}")

    return saved_files


# Backward-compatible A-2 API name.
def generate_ppa_a2_instance_bt_files(
    global_plan: dict,
    *,
    output_dir: str = PPA_INSTANCE_BT_DIR,
    total_robots: int = 9,
) -> list[str]:
    return generate_ppa_instance_bt_files(
        global_plan,
        output_dir=output_dir,
        total_robots=total_robots,
    )