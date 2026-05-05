"""
ppa_bt_synthesizer.py
=====================

PPA IdenticalBT synthesizer for Step 1.

Supported versions
------------------
A-1: Local self-resolution
    - If closer_zone is blocked, the allocated mover robot clears the blocker by itself.
    - Uses ResolveBlockingObject.

A-2: Help-request as task
    - If closer_zone is blocked, the mover publishes a CLEAR_ZONE help request.
    - Other robots receive that request in SelectContributableTask and treat it like a normal move task.
    - Uses the same PPA_MoveCubeToCloserZone_A2 subtree for both normal tasks and help tasks.

This file only generates / validates BT XML.
It does not depend on ROS, py_bt_ros, Ollama, or Claude API.
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from xml.dom import minidom
from typing import Iterable


PPA_A1_IDENTICAL_BT_FILE = "PPA_A1_IdenticalBT.xml"
PPA_A2_IDENTICAL_BT_FILE = "PPA_A2_IdenticalBT.xml"

# Backward-compatible default.
# If older code imports PPA_IDENTICAL_BT_FILE / synthesize_ppa_identical_bt(),
# it will use A-2 because A-2 is the current selected direction.
PPA_IDENTICAL_BT_FILE = PPA_A2_IDENTICAL_BT_FILE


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


def _append_groot2_tree_nodes_model(root: ET.Element, *, version: str) -> None:
    model = ET.SubElement(root, "TreeNodesModel")

    # Conditions
    _add_node_model(model, "Condition", "AllGoalsSatisfied")
    _add_node_model(model, "Condition", "ItemAt", ["cube", "zone"])
    _add_node_model(model, "Condition", "IsHolding", ["robot", "cube"])
    _add_node_model(model, "Condition", "RobotAt", ["robot", "zone"])
    _add_node_model(model, "Condition", "ZoneFree", ["zone"])

    # Common actions
    _add_node_model(model, "Action", "UpdateSimState")
    _add_node_model(model, "Action", "SelectContributableTask")
    _add_node_model(model, "Action", "AllocationCheck")
    _add_node_model(model, "Action", "Reach", ["zone"])
    _add_node_model(model, "Action", "Pick", ["cube"])
    _add_node_model(model, "Action", "Place", ["cube", "zone"])
    _add_node_model(model, "Action", "AlwaysSuccess", ["name"])

    # Version-specific actions
    if version == "a1":
        _add_node_model(model, "Action", "ResolveBlockingObject", ["robot", "zone"])
    elif version == "a2":
        _add_node_model(model, "Action", "PublishHelpRequest", ["robot", "zone"])
    else:
        raise ValueError(f"Unsupported PPA version: {version}")


def _wrap_as_groot2_bt(subtree: ET.Element, *, tree_id: str, version: str) -> ET.Element:
    root = ET.Element(
        "root",
        {
            "BTCPP_format": "4",
            "main_tree_to_execute": tree_id,
        },
    )
    behavior_tree = ET.SubElement(root, "BehaviorTree", {"ID": tree_id})
    behavior_tree.append(subtree)
    _append_groot2_tree_nodes_model(root, version=version)
    return root


def _write_xml(root: ET.Element, output_path: str) -> str:
    output_dir = os.path.dirname(output_path)
    if output_dir:
        os.makedirs(output_dir, exist_ok=True)

    xml_text = _pretty_xml(root)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write(xml_text)

    return output_path


# ---------------------------------------------------------------------------
# A-1: Local self-resolution
# ---------------------------------------------------------------------------

def build_ppa_a1_identical_move_subtree() -> ET.Element:
    """
    Build the reusable A-1 ProblemSolvingBT subtree.

    Blackboard keys expected at runtime:
        robot_id
        target_cube
        cube_current_zone
        closer_zone

    A-1 order:
        1. Check closer_zone placeability first.
        2. If blocked, ResolveBlockingObject by the same mover robot.
        3. Pick target cube.
        4. Reach closer_zone.
        5. Place target cube.
    """

    root = ET.Element("ReactiveFallback", {"name": "PPA_MoveCubeToCloserZone_A1"})

    # Post-condition: if target cube is already at closer_zone, this subtree succeeds.
    root.append(_leaf("ItemAt", cube="{target_cube}", zone="{closer_zone}"))

    sequence = _append(root, ET.Element("ReactiveSequence", {"name": "SatisfyPreconditionsAndMove"}))

    # A-1 핵심: target cube를 들기 전에 closer_zone을 먼저 확보한다.
    ensure_placeable = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCloserZonePlaceable"}))
    ensure_placeable.append(_leaf("ZoneFree", zone="{closer_zone}"))
    ensure_placeable.append(_leaf("ResolveBlockingObject", robot="{robot_id}", zone="{closer_zone}"))

    # Ensure target cube is held.
    ensure_holding = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCubeIsHeld"}))
    ensure_holding.append(_leaf("IsHolding", robot="{robot_id}", cube="{target_cube}"))

    pick_sequence = _append(ensure_holding, ET.Element("ReactiveSequence", {"name": "PickTargetCube"}))

    ensure_at_cube_zone = _append(pick_sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCubeZone"}))
    ensure_at_cube_zone.append(_leaf("RobotAt", robot="{robot_id}", zone="{cube_current_zone}"))
    ensure_at_cube_zone.append(_leaf("Reach", zone="{cube_current_zone}"))

    pick_sequence.append(_leaf("Pick", cube="{target_cube}"))

    # Ensure robot is at closer_zone.
    ensure_at_closer_zone = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCloserZone"}))
    ensure_at_closer_zone.append(_leaf("RobotAt", robot="{robot_id}", zone="{closer_zone}"))
    ensure_at_closer_zone.append(_leaf("Reach", zone="{closer_zone}"))

    # Place has to do its own final safety check in the implementation.
    sequence.append(_leaf("Place", cube="{target_cube}", zone="{closer_zone}"))

    return root


def build_ppa_a1_identical_bt_root() -> ET.Element:
    """
    A-1 IdenticalBT.

    Root
    └── ReactiveFallback
        ├── AllGoalsSatisfied
        └── ReactiveSequence
            ├── UpdateSimState
            ├── SelectContributableTask
            ├── AllocationCheck
            └── PPA_MoveCubeToCloserZone_A1
    """

    root = ET.Element("ReactiveFallback", {"name": "Root"})
    root.append(_leaf("AllGoalsSatisfied"))

    normal_sequence = _append(root, ET.Element("ReactiveSequence", {"name": "NormalMoveTask"}))
    normal_sequence.append(_leaf("UpdateSimState"))
    normal_sequence.append(_leaf("SelectContributableTask"))
    normal_sequence.append(_leaf("AllocationCheck"))
    normal_sequence.append(build_ppa_a1_identical_move_subtree())

    return root


def synthesize_ppa_a1_identical_bt(output_path: str = PPA_A1_IDENTICAL_BT_FILE) -> str:
    tree_id = "PPA_A1_IdenticalBT"
    root = _wrap_as_groot2_bt(build_ppa_a1_identical_bt_root(), tree_id=tree_id, version="a1")
    saved_path = _write_xml(root, output_path)
    print(f"[PPA A1 IDENTICAL SAVED] {saved_path}")
    return saved_path


# ---------------------------------------------------------------------------
# A-2: Help request as normal task candidate
# ---------------------------------------------------------------------------

def build_ppa_a2_identical_move_subtree() -> ET.Element:
    """
    Build the reusable A-2 ProblemSolvingBT subtree.

    Blackboard keys expected at runtime:
        robot_id
        target_cube
        cube_current_zone
        closer_zone

    Important:
        target_cube is not necessarily an original task cube.
        For a help request task, target_cube can be the blocking object,
        and closer_zone can be a selected temporary free zone.

    A-2 order:
        1. If closer_zone is blocked, PublishHelpRequest.
        2. Do not wait here.
        3. Continue to pick target_cube.
        4. Reach closer_zone.
        5. Place target_cube.
    """

    root = ET.Element("ReactiveFallback", {"name": "PPA_MoveCubeToCloserZone_A2"})

    # Post-condition.
    root.append(_leaf("ItemAt", cube="{target_cube}", zone="{closer_zone}"))

    sequence = _append(root, ET.Element("ReactiveSequence", {"name": "SatisfyPreconditionsAndMove"}))

    # A-2 핵심: blocked이면 help request를 publish하고, mover는 target pick으로 진행한다.
    ensure_placeable = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCloserZonePlaceable"}))
    ensure_placeable.append(_leaf("ZoneFree", zone="{closer_zone}"))
    ensure_placeable.append(_leaf("PublishHelpRequest", robot="{robot_id}", zone="{closer_zone}"))

    # Ensure selected target cube is held.
    ensure_holding = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureCubeIsHeld"}))
    ensure_holding.append(_leaf("IsHolding", robot="{robot_id}", cube="{target_cube}"))

    pick_sequence = _append(ensure_holding, ET.Element("ReactiveSequence", {"name": "PickTargetCube"}))

    ensure_at_cube_zone = _append(pick_sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCubeZone"}))
    ensure_at_cube_zone.append(_leaf("RobotAt", robot="{robot_id}", zone="{cube_current_zone}"))
    ensure_at_cube_zone.append(_leaf("Reach", zone="{cube_current_zone}"))

    pick_sequence.append(_leaf("Pick", cube="{target_cube}"))

    # Ensure robot is at closer_zone.
    ensure_at_closer_zone = _append(sequence, ET.Element("ReactiveFallback", {"name": "EnsureRobotAtCloserZone"}))
    ensure_at_closer_zone.append(_leaf("RobotAt", robot="{robot_id}", zone="{closer_zone}"))
    ensure_at_closer_zone.append(_leaf("Reach", zone="{closer_zone}"))

    # Final safety check must be implemented in Place.
    sequence.append(_leaf("Place", cube="{target_cube}", zone="{closer_zone}"))

    return root


def build_ppa_a2_identical_bt_root() -> ET.Element:
    """
    A-2 IdenticalBT.

    Root
    └── ReactiveFallback
        ├── AllGoalsSatisfied
        └── ReactiveSequence
            ├── UpdateSimState
            ├── SelectContributableTask
            ├── AllocationCheck
            └── PPA_MoveCubeToCloserZone_A2

    Help requests are handled inside SelectContributableTask.
    There is intentionally no separate HandleHelpRequest branch.
    """

    root = ET.Element("ReactiveFallback", {"name": "Root"})
    root.append(_leaf("AllGoalsSatisfied"))

    task_sequence = _append(root, ET.Element("ReactiveSequence", {"name": "SelectAllocateAndExecuteTask"}))
    task_sequence.append(_leaf("UpdateSimState"))
    task_sequence.append(_leaf("SelectContributableTask"))
    task_sequence.append(_leaf("AllocationCheck"))
    task_sequence.append(build_ppa_a2_identical_move_subtree())

    return root


def synthesize_ppa_a2_identical_bt(output_path: str = PPA_A2_IDENTICAL_BT_FILE) -> str:
    tree_id = "PPA_A2_IdenticalBT"
    root = _wrap_as_groot2_bt(build_ppa_a2_identical_bt_root(), tree_id=tree_id, version="a2")
    saved_path = _write_xml(root, output_path)
    print(f"[PPA A2 IDENTICAL SAVED] {saved_path}")
    return saved_path


# ---------------------------------------------------------------------------
# Backward-compatible public API
# ---------------------------------------------------------------------------

def normalize_ppa_version(version: str | None) -> str:
    if version is None:
        return "a2"

    v = str(version).strip().lower().replace("-", "")
    if v in {"1", "a1", "ppa1"}:
        return "a1"
    if v in {"2", "a2", "ppa2"}:
        return "a2"

    raise ValueError(f"Unsupported PPA version: {version}. Use 'a1' or 'a2'.")


def synthesize_ppa_identical_bt(
    output_path: str | None = None,
    *,
    version: str = "a2",
) -> str:
    """
    Backward-compatible wrapper.

    Default is A-2 because the current selected architecture treats
    help requests as normal task candidates.
    """

    v = normalize_ppa_version(version)

    if v == "a1":
        return synthesize_ppa_a1_identical_bt(output_path or PPA_A1_IDENTICAL_BT_FILE)

    if v == "a2":
        return synthesize_ppa_a2_identical_bt(output_path or PPA_A2_IDENTICAL_BT_FILE)

    raise AssertionError("unreachable")


# ---------------------------------------------------------------------------
# Validation
# ---------------------------------------------------------------------------

def _collect_tags(root: ET.Element) -> set[str]:
    return {elem.tag for elem in root.iter()}


def _collect_model_ids(root: ET.Element) -> set[str]:
    ids: set[str] = set()
    for elem in root.findall(".//TreeNodesModel/*"):
        node_id = elem.attrib.get("ID")
        if node_id:
            ids.add(node_id)
    return ids


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def validate_ppa_identical_bt(
    xml_path: str | None = None,
    *,
    version: str | None = None,
    verbose: bool = True,
) -> bool:
    """
    Validate generated IdenticalBT XML.

    Checks:
        - XML is parseable.
        - root has main_tree_to_execute.
        - matching BehaviorTree exists.
        - required node tags exist.
        - required TreeNodesModel IDs exist.

    Returns True if valid.
    Raises ValueError / ET.ParseError on failure.
    """

    v = normalize_ppa_version(version)

    if xml_path is None:
        xml_path = PPA_A1_IDENTICAL_BT_FILE if v == "a1" else PPA_A2_IDENTICAL_BT_FILE

    tree = ET.parse(xml_path)
    root = tree.getroot()

    main_tree = root.attrib.get("main_tree_to_execute")
    _require(bool(main_tree), f"{xml_path}: missing root@main_tree_to_execute")

    behavior_trees = root.findall("./BehaviorTree")
    _require(bool(behavior_trees), f"{xml_path}: missing BehaviorTree element")

    matching = [bt for bt in behavior_trees if bt.attrib.get("ID") == main_tree]
    _require(bool(matching), f"{xml_path}: no BehaviorTree with ID={main_tree!r}")

    tags = _collect_tags(root)
    model_ids = _collect_model_ids(root)

    common_required_tags = {
        "root",
        "BehaviorTree",
        "TreeNodesModel",
        "ReactiveFallback",
        "ReactiveSequence",
        "AllGoalsSatisfied",
        "UpdateSimState",
        "SelectContributableTask",
        "AllocationCheck",
        "ItemAt",
        "ZoneFree",
        "IsHolding",
        "RobotAt",
        "Reach",
        "Pick",
        "Place",
    }

    version_required_tags = {
        "a1": {"ResolveBlockingObject"},
        "a2": {"PublishHelpRequest"},
    }[v]

    required_tags = common_required_tags | version_required_tags
    missing_tags = sorted(required_tags - tags)
    _require(not missing_tags, f"{xml_path}: missing node tags: {missing_tags}")

    # TreeNodesModel should also declare every custom leaf node.
    required_model_ids = {
        "AllGoalsSatisfied",
        "UpdateSimState",
        "SelectContributableTask",
        "AllocationCheck",
        "ItemAt",
        "ZoneFree",
        "IsHolding",
        "RobotAt",
        "Reach",
        "Pick",
        "Place",
        "AlwaysSuccess",
    } | version_required_tags

    missing_model_ids = sorted(required_model_ids - model_ids)
    _require(not missing_model_ids, f"{xml_path}: missing TreeNodesModel IDs: {missing_model_ids}")

    if v == "a1":
        _require("PublishHelpRequest" not in tags, f"{xml_path}: A-1 must not include PublishHelpRequest")
    if v == "a2":
        _require("ResolveBlockingObject" not in tags, f"{xml_path}: A-2 must not include ResolveBlockingObject")

    if verbose:
        print(f"[PPA IDENTICAL VALID] {xml_path} ({v.upper()})")

    return True


def validate_many(paths: Iterable[str], *, version: str, verbose: bool = True) -> bool:
    for path in paths:
        validate_ppa_identical_bt(path, version=version, verbose=verbose)
    return True


if __name__ == "__main__":
    a1 = synthesize_ppa_a1_identical_bt()
    validate_ppa_identical_bt(a1, version="a1")

    a2 = synthesize_ppa_a2_identical_bt()
    validate_ppa_identical_bt(a2, version="a2")