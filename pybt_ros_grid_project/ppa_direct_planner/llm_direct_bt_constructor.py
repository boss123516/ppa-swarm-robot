# llm_direct_bt_constructor.py
# LLM-Direct baseline: LLM이 ReactiveFallback BT subtree XML을 직접 생성.
# PA-BT와의 ablation 짝 — wrapping 책임만 알고리즘 → LLM으로 이동.
# High-level decomposition은 PA-BT와 동일 (controlled comparison).

import datetime
import importlib
import os
import re
import time
import xml.etree.ElementTree as ET

from modules.base_bt_nodes import BTNodeList, ReactiveFallback, ReactiveSequence
from modules import base_bt_nodes
from modules.utils import config
from modules.world_view import WorldView

from ppa_planner.ppa_bt_constructor import (
    llm_provider,
    initialize_simulation_time,
    query_high_level_planner,
    create_goal_placeholder,
    _make_node_id,
    _node_id_to_class_name,
    _format_node_list,
    replace_node_with_ppa_bt,
    save_tree_as_xml,
    get_output_path,
    find_failed_conditions,
)

bt_module = importlib.import_module(config.get('scenario').get('environment') + ".bt_nodes")


def _save_subtree_xml(failed_condition: str, xml_str: str):
    if not xml_str:
        return
    try:
        from ppa_planner.ppa_bt_constructor import Simulation_start_time
        if Simulation_start_time is None:
            sim_id = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        else:
            sim_id = Simulation_start_time
        output_dir = config.get('scenario', {}).get('result_path', 'results')
        date_folder = datetime.datetime.now().strftime("%Y-%m-%d")
        sim_dir = os.path.join(output_dir, date_folder, sim_id)
        os.makedirs(sim_dir, exist_ok=True)

        if not hasattr(_save_subtree_xml, "_counter"):
            _save_subtree_xml._counter = 0
        _save_subtree_xml._counter += 1
        seq = _save_subtree_xml._counter

        log_path = os.path.join(sim_dir, "llm_direct_subtrees.log")
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        sep = "=" * 70
        block = (
            f"\n{sep}\n"
            f"[{seq:03d}] {ts}  failed_condition: {failed_condition}\n"
            f"{sep}\n"
            f"{xml_str.strip()}\n"
        )
        with open(log_path, "a", encoding="utf-8") as f:
            f.write(block)
    except Exception as e:
        print(f"[LLM-Direct] Failed to save subtree XML: {e}")


def query_low_level_direct(failed_condition, blackboard=None):
    """LLM이 BT subtree XML을 직접 출력. PPA tuple 아님, 알고리즘 wrapping 없음."""
    available_actions = bt_module.CUSTOM_ACTION_NODES
    available_conditions = bt_module.CUSTOM_CONDITION_NODES

    actions_desc = _format_node_list(available_actions)
    conditions_desc = _format_node_list(available_conditions)

    world_json = ""
    if blackboard:
        wv = WorldView(blackboard)
        if wv.is_ready():
            world_json = wv.format_json()

    prompt = f"""### ROLE
    You generate a complete BT subtree (XML) for one failed condition.
    A separate runtime ticks the tree and re-expands any precondition that later fails.
    Your only job: pick ONE action whose immediate effect equals the failed condition, list its preconditions, and wrap them in the XML format shown in OUTPUT FORMAT below.

    ### SYSTEM PRINCIPLE
    - **Markovian preconditions**: A precondition is what the action REQUIRES, not what you can INFER. It must reference the action's target cell only. Facts about other cells, or that follow from current state, are NOT preconditions.
    - **Immediate effect = failed condition** (same predicate AND same parameters). NEVER think "eventually" or "will lead to" — that's forward planning, FORBIDDEN.
    - Pre-conditions MAY be FALSE right now. That is EXPECTED — the runtime will recursively establish them later.
    - Use ONLY the CURRENT world state shown in DOMAIN KNOWLEDGE. Do NOT imagine state changes from prior chain steps — each subtree is derived independently.
    - Preconditions MUST be chosen ONLY from the Available Conditions list. Do NOT invent predicates.
    - Reason concisely; once action and preconditions are decided, stop and output XML.

    ### DOMAIN KNOWLEDGE
    - Available Actions:
    {actions_desc}
    - Available Conditions:
    {conditions_desc}
    - Current World State (JSON):
    {world_json}

    ### RULES
    1. RESPECT CONDITION PROPERTIES: Each condition's definition specifies
       STATIC vs DYNAMIC. STATIC arguments cannot be changed by recursion.
       DYNAMIC preconditions can be currently false — recursion will satisfy them.

       When satisfying a failed condition would violate a STATIC constraint,
       this signals the need for RELAY: keep STATIC arguments valid and use
       DYNAMIC preconditions as relay points. See [Relay Example].
    2. ORDERING: 'Object existence' conditions MUST precede 'Robot position' conditions in pre_conditions.
    3. COLLISION: On conflict, use 'Place' to return the held item to its 'origin' cell (shown in items[item].origin).
    4. ACTION PARAMETER SELECTION:
       When choosing the action's parameters:
       (a) Robot: among robots whose reach list INCLUDES the action's target cell, prefer the one whose reach list is closest to the item's location.
       (b) Cell: prefer the cell closest to the item's location.

    ### TARGET
    Failed Condition to solve: "{failed_condition}"

    ### EXAMPLES
    [Direct Example] ItemAt(item_id=box, cell_id=2,2) FAILED. box at 2,3. R0 reach: [2,2, 2,3]. →
    <ReactiveFallback>
      <ItemAt item_id="box" cell_id="2,2"/>
      <ReactiveSequence>
        <IsHolding robot_id="R0" item_id="box"/>
        <IsRobotAt robot_id="R0" cell_id="2,2"/>
        <Place robot_id="R0"/>
      </ReactiveSequence>
    </ReactiveFallback>

    [Relay Example] IsHolding(robot_id=R14, item_id=box) FAILED. box at 0,0. R14.canReach: [3,2, 3,3, 4,2, 4,3].
    Reason: R14 cannot reach 0,0. Among R14.canReach, 3,2 is closest to box. ItemAt(box, 3,2) is DYNAMIC — recursion relays box from 0,0 to 3,2 via other robots. →
    <ReactiveFallback>
      <IsHolding robot_id="R14" item_id="box"/>
      <ReactiveSequence>
        <ItemAt item_id="box" cell_id="3,2"/>
        <IsRobotAt robot_id="R14" cell_id="3,2"/>
        <Pick robot_id="R14"/>
      </ReactiveSequence>
    </ReactiveFallback>

    ### OUTPUT FORMAT
    Reply STRICTLY in this XML format (replace placeholders with actual names from Available lists):
    <ReactiveFallback>
      <ConditionName key="value" .../>           
      <ReactiveSequence>
        <ConditionName key="value" .../>
        <ActionName key="value" .../>
      </ReactiveSequence>
    </ReactiveFallback>

    DO NOT use literal tags like <PostCondition>, <Precondition>, or <Action> — those are placeholders.
    Use the ACTUAL names.
    No JSON, no explanation, no markdown code fence.
    """

    print(f"[Low-level Direct] Querying for failed condition: {failed_condition}")
    start_time = time.time()
    response = llm_provider.generate(prompt, response_format="text")
    end_time = time.time()
    print(f"[Low-level Direct] Response: {response}")
    print(f"[Low-level Direct] Latency: {end_time - start_time:.2f}s")
    _save_subtree_xml(failed_condition, response)
    return response


def _xml_element_to_node(element, agent):
    """단일 XML element → BT node 인스턴스 (재귀)."""
    tag = element.tag
    attrs = dict(element.attrib)

    if tag in ("ReactiveFallback", "ReactiveSequence", "Fallback", "Sequence", "Parallel"):
        children = [_xml_element_to_node(c, agent) for c in element]
        children = [c for c in children if c is not None]
        cls = getattr(base_bt_nodes, tag, None)
        if cls is None:
            print(f"[XML Parse] Unknown control node: {tag}")
            return None
        if tag == "Parallel":
            return cls(tag, children, success_count=len(children))
        return cls(tag, children)

    cls = getattr(bt_module, tag, None)
    if cls is None:
        print(f"[XML Parse] Unknown leaf node: {tag}")
        return None
    try:
        node = cls(tag, agent, **attrs)
        node.node_id = _make_node_id(tag, attrs)
        return node
    except Exception as e:
        print(f"[XML Parse] Failed to instantiate {tag}({attrs}): {e}")
        return None


def parse_subtree_xml(xml_str, agent):
    """LLM 출력 XML → BT subtree."""
    if not xml_str or not xml_str.strip():
        return None
    s = xml_str.strip()
    if s.startswith("```"):
        s = s.split("\n", 1)[1] if "\n" in s else s
        if s.endswith("```"):
            s = s.rsplit("```", 1)[0]
        s = s.strip()
    try:
        root = ET.fromstring(s)
    except ET.ParseError as e:
        print(f"[XML Parse] Error: {e}")
        return None

    subtree = _xml_element_to_node(root, agent)
    if subtree and hasattr(subtree, 'children') and subtree.children:
        first = subtree.children[0]
        if hasattr(first, 'set_expanded'):
            first.set_expanded()
    return subtree


def expand_behavior_tree_byLLM_direct(tree, failed_condition, agent, blackboard):
    """LLM-Direct: PA-BT와 동일 인터페이스, low-level만 LLM이 XML 직접 생성."""
    initialize_simulation_time()

    if failed_condition == "AlwaysFailure":
        user_command = blackboard.get("user_command", "")
        response = query_high_level_planner(user_command, blackboard)
        goals = response.get("goals", [])

        if not goals:
            print("[ERROR] No goals returned from High-level Planner")
            return tree

        goal_nodes = [create_goal_placeholder(goal, agent) for goal in goals]
        for g, node in zip(goals, goal_nodes):
            print(f"[High-level] Goal: {g} -> node_id: {node.node_id}")

        control = response.get("control")
        if not control:
            print("[ERROR] No control node returned from High-level Planner")
            return tree
        control_class = getattr(base_bt_nodes, control, None)
        if not control_class:
            print(f"[ERROR] Invalid control node: {control}")
            return tree
        if control == "Parallel":
            goals_node = control_class(control, goal_nodes, success_count=len(goal_nodes))
        else:
            goals_node = control_class(control, goal_nodes)

        termination = response.get("termination")
        if termination:
            term_name, term_params = termination
            term_class = getattr(bt_module, term_name)
            term_node = term_class(term_name, agent, **term_params)
            term_node.node_id = _make_node_id(term_name, term_params)
            term_node.set_expanded()
            new_tree = ReactiveFallback("ReactiveFallback", [term_node, goals_node])
        else:
            new_tree = goals_node

        tree = replace_node_with_ppa_bt(tree, failed_condition, new_tree)
        if failed_condition in blackboard:
            del blackboard[failed_condition]

    else:
        xml_str = query_low_level_direct(failed_condition, blackboard)
        new_subtree = parse_subtree_xml(xml_str, agent)
        if new_subtree is not None:
            tree = replace_node_with_ppa_bt(tree, failed_condition, new_subtree)
            if failed_condition in blackboard:
                del blackboard[failed_condition]
        else:
            print(f"[WARNING] No valid subtree for: {failed_condition}")

    save_tree_as_xml(tree, get_output_path(agent))
    return tree
