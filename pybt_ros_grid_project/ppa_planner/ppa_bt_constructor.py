# ppa_bt_expansion.py
from modules.base_bt_nodes import Status, ReactiveFallback, ReactiveSequence, BTNodeList
from modules import base_bt_nodes
from modules.utils import config
from modules.llm_provider import create_llm_provider
from modules.world_view import WorldView
from xml.dom import minidom
import xml.etree.ElementTree as ET
import csv
import os
import datetime
import importlib
import time
import re

bt_module = importlib.import_module(config.get('scenario').get('environment') + ".bt_nodes")


def _parse_node_expr(expr):
    """'NodeName(param1=val1, param2=val2)' → ('NodeName', {param1: val1, ...})
       'NodeName(val1, val2)' → positional params mapped via NODE_DESCRIPTIONS
       'NodeName' → ('NodeName', {})"""
    expr = expr.strip().strip("'\"")
    expr = re.sub(r'\(\s*\)$', '', expr)
    match = re.match(r'^(\w+)\((.+)\)$', expr)
    if match:
        name = match.group(1)
        params_str = match.group(2)
        params = {}
        if '=' in params_str:
            for pair in re.split(r',\s*(?=\w+=)', params_str):
                if '=' in pair:
                    k, v = pair.split('=', 1)
                    params[k.strip()] = v.strip().strip("'\"")
        else:
            descs = getattr(bt_module, 'NODE_DESCRIPTIONS', {})
            desc = descs.get(name, '')
            param_names = []
            if 'Params:' in desc:
                for p in desc.split('Params:')[1].strip().split(','):
                    pname = p.strip().split('(')[0].strip()
                    if pname and pname.lower() != 'none':
                        param_names.append(pname)
            parts = params_str.split(',')
            n = len(param_names)
            if n > 0 and len(parts) > n:
                values = [p.strip().strip("'\"") for p in parts[:n-1]]
                values.append(','.join(p.strip().strip("'\"") for p in parts[n-1:]))
            else:
                values = [v.strip().strip("'\"") for v in parts]
            for k, v in zip(param_names, values):
                params[k] = v
        return name, params
    return expr, {}


def _node_expr_to_str(node_tuple):
    name, params = node_tuple
    if params:
        params_str = ", ".join(f"{k}={v}" for k, v in sorted(params.items()))
        return f"{name}({params_str})"
    return name


def _node_id_to_class_name(node_id):
    """node_id에서 클래스 이름 추출. bt_module에 있는 이름과 매칭"""
    all_nodes = (BTNodeList.ACTION_NODES + BTNodeList.CONDITION_NODES + BTNodeList.CONTROL_NODES)
    for n in sorted(all_nodes, key=len, reverse=True):
        if node_id == n or node_id.startswith(n + "_"):
            return n
    return node_id


def _make_node_id(name, params):
    """파라미터를 조합해서 유니크 node_id 생성. param key alphabetical sort로 일관성 보장.
    e.g. ('ItemAt', {item_id: 'orange_box', cell_id: '2,1'}) → 'ItemAt_2,1_orange_box'
    (cell_id < item_id 알파벳 순)"""
    if not params:
        return name
    return name + "_" + "_".join(str(v) for k, v in sorted(params.items()))


def _find_node_by_id(tree, node_id):
    """트리에서 node_id로 노드 찾기"""
    if getattr(tree, 'node_id', None) == node_id:
        return tree
    if hasattr(tree, 'children'):
        for child in tree.children:
            found = _find_node_by_id(child, node_id)
            if found:
                return found
    return None


def _node_to_display(node):
    """BT 노드를 'ClassName(param=value)' 형태 문자열로."""
    import inspect
    class_name = _node_id_to_class_name(getattr(node, 'node_id', '') or '')
    try:
        init_params = set(inspect.signature(type(node).__init__).parameters.keys()) - {'self', 'name', 'agent'}
        params = {k: getattr(node, k) for k in init_params if hasattr(node, k)}
    except (ValueError, TypeError):
        params = {}
    return _node_expr_to_str((class_name, params))


def _detect_cycle(failed_condition, pre_conds, ancestors):
    """Cycle 검사 — self-loop + ancestor cycle 둘 다 감지.
    Returns: violations (list). 빈 리스트면 cycle 없음.
    - self-loop: pre의 node_id가 failed_condition과 같으면 (pre == post)
    - ancestor cycle: pre display string이 ancestors와 매칭"""
    violations = []
    anc_set = set(ancestors or [])
    for p in pre_conds:
        if isinstance(p, tuple):
            pre_node_id = _make_node_id(p[0], p[1])
            pre_str = _node_expr_to_str(p)
            if pre_node_id == failed_condition:
                violations.append(pre_str)  # self-loop
            elif pre_str in anc_set:
                violations.append(pre_str)  # ancestor cycle
    return violations


def _find_ancestor_conditions(tree, target_id):
    """target_id 노드의 조상 post-condition 목록을 반환.
    PA-BT 구조: ReactiveFallback[PostCondition, ReactiveSequence[PreConditions..., Action]]
    ReactiveFallback의 첫 자식이 아닌 자식으로 내려갈 때, 첫 자식이 조상."""
    def walk(node, chain):
        if getattr(node, 'node_id', None) == target_id:
            return chain
        if not hasattr(node, 'children') or not node.children:
            return None
        is_fallback = 'Fallback' in type(node).__name__
        for i, child in enumerate(node.children):
            new_chain = chain
            if is_fallback and i > 0:
                first = node.children[0]
                disp = _node_to_display(first)
                if disp:
                    new_chain = chain + [disp]
            found = walk(child, new_chain)
            if found is not None:
                return found
        return None
    return walk(tree, []) or []


def _format_node_list(node_names, descriptions=None):
    """노드 이름 + description을 포맷"""
    if descriptions is None:
        descriptions = getattr(bt_module, 'NODE_DESCRIPTIONS', {})
    lines = []
    for name in node_names:
        desc = descriptions.get(name, '')
        if desc:
            lines.append(f"  - {name}: {desc}")
        else:
            lines.append(f"  - {name}")
    return "\n".join(lines)

Simulation_start_time = None

llm_provider = create_llm_provider(config)

def initialize_simulation_time():
    """ Initialize simulation start time only once """
    global Simulation_start_time
    if Simulation_start_time is None:
        Simulation_start_time = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

# High-level Planner: Generate sequential goals from user command
def query_high_level_planner(user_command, blackboard=None):
    """Query LLM for top-level goals (AlwaysFailure expansion)"""
    available_conditions = bt_module.CUSTOM_CONDITION_NODES

    conditions_desc = _format_node_list(available_conditions)
    control_desc = _format_node_list(BTNodeList.CONTROL_NODES, BTNodeList.CONTROL_NODE_DESCRIPTIONS)

    world_json = ""
    if blackboard:
        wv = WorldView(blackboard)
        if wv.is_ready():
            world_json = wv.format_json()

    prompt = f"""### ROLE
    You are a high-level behavior tree planner. Decompose a user command into final sub-goals.

    ### SYSTEM PRINCIPLE
    - Sub-goals: FINAL target states only. Do NOT include intermediate steps like IsHolding or IsRobotAt — PA-BT low-level planner expands those automatically via backward chaining.
    - Termination: a check-only condition that verifies overall completion. Must DIFFER from sub-goals.
    - Control: how to organize sub-goals (Parallel for independent, Sequence for ordered dependencies).

    ### WORLD STATE STRUCTURE
    The world state JSON contains:
    - "boxes": items with a goal cell (must reach their goal).
    - "rocks": movable obstacles with NO goal. If a rock sits on a relay cell needed by any box,
      include it as a sub-goal (ItemAt) pointing to any free, non-pit, non-relay cell.
    - "static_obstacles": permanently unreachable cells (pits).
      NEVER plan any sub-goal targeting a static_obstacle cell.

    ### DOMAIN KNOWLEDGE
    - Available Conditions:
    {conditions_desc}
    - Available Control Nodes:
    {control_desc}
    - Current World State (JSON):
    {world_json}

    ### TARGET
    User command: "{user_command}"

    ### EXAMPLES
    # Example 1: rock on relay cell, non-relay destination available → place there
    Command: "두박스를 목표위치로"
    World: green_box at 0,0 (goal 2,2), blue_box at 2,0 (goal 0,2), rock0 at 1,1
    static_obstacles: [0,1]
    reach_index: {{0,0:[R0], 1,0:[R0,R2], 1,1:[R0,R1,R2,R3], 1,2:[R1,R3], 2,0:[R2], 2,1:[R2,R3], 2,2:[R3], 0,2:[R1]}}
    Relay cells for green_box (0,0→2,2): 1,1 (R0↔R3 handoff)
    Relay cells for blue_box (2,0→0,2): 1,2 (R3↔R1 handoff)
    → rock0 at 1,1 is on green_box relay cell.
    → Non-relay free cells in robots near rock (R0,R1,R2,R3 all reach 1,1): 2,1 (not pit, not box, not relay)
    → Place rock0 at 2,1.
    {{"termination": "AllGoalsSatisfied", "goals": ["ItemAt(item_id=rock0, cell_id=2,1)", "ItemAt(item_id=green_box, cell_id=2,2)", "ItemAt(item_id=blue_box, cell_id=0,2)"], "control": "Parallel"}}

    # Example 2: rock on goal cell, only relay cells available → use relay cell (unavoidable)
    Command: "두박스를 목표위치로"
    World: red_box at 2,2 (goal 0,0), yellow_box at 0,2 (goal 2,0), rock0 at 0,0
    static_obstacles: [1,0]
    reach_index: {{0,0:[R0], 0,1:[R0,R1], 0,2:[R1], 1,1:[R0,R1,R2,R3], 1,2:[R1,R3], 2,1:[R2,R3], 2,2:[R3]}}
    Relay cells for red_box (2,2→0,0): 1,1 (handoff)
    Relay cells for yellow_box (0,2→2,0): 1,2, 1,1 (handoff)
    → rock0 at 0,0 is ON red_box's goal cell. Must clear.
    → Non-relay free cells reachable by R0 (reaches 0,0): only 0,1 — but 0,1 is static_obstacle. No non-relay option.
    → Fall back: use closest relay cell. 1,1 is reachable and closest.
    → Place rock0 at 1,1 (relay, but unavoidable — IsCollisionFree handles runtime conflict).
    {{"termination": "AllGoalsSatisfied", "goals": ["ItemAt(item_id=rock0, cell_id=1,1)", "ItemAt(item_id=red_box, cell_id=0,0)", "ItemAt(item_id=yellow_box, cell_id=2,0)"], "control": "Parallel"}}

    # Example 3: rock not blocking anything → no rock sub-goal
    Command: "두박스를 목표위치로"
    World: red_box at 0,0 (goal 1,0), blue_box at 2,2 (goal 2,1), rock0 at 2,0
    → rock0 at 2,0 is not on any box current/goal/relay cell. No rock sub-goal needed.
    {{"termination": "AllGoalsSatisfied", "goals": ["ItemAt(item_id=red_box, cell_id=1,0)", "ItemAt(item_id=blue_box, cell_id=2,1)"], "control": "Parallel"}}

    ### ROCK DESTINATION RULE
    When placing a rock sub-goal, choose the destination cell by priority:

    Priority 1 (preferred): cells that are reachable by a robot near the rock AND satisfy ALL:
      - not a static_obstacle
      - not a box's current cell
      - not a box's goal cell
      - not the rock's own current cell
      - not a relay cell for any box

    Priority 2 (fallback — only if Priority 1 yields no candidates): same as above but relay cells ARE allowed.
    IsCollisionFree will handle the runtime conflict if a relay cell is used.

    In both cases: among valid candidates, pick the closest cell to the rock's current position.

    ### WHEN TO INCLUDE ROCK AS SUB-GOAL
    Include a rock sub-goal if the rock is on ANY of:
    - A box's goal cell
    - A box's current cell (source)
    - A relay cell needed for any box's handoff path

    ### OUTPUT FORMAT
    Reply STRICTLY in JSON format:
    {{"termination": "ConditionName", "goals": ["NodeName(param1=value1)", ...], "control": "ControlNodeName"}}
    """

    print(f"[High-level Planner] Querying for user command: {user_command}")

    start_time = time.time()
    response = llm_provider.generate(prompt)
    end_time = time.time()

    print(f"[High-level Planner] Response: {response}")
    print(f"[High-level Planner] Latency: {end_time - start_time:.2f}s")

    return parse_high_level_response(response)

# Low-level Planner: Generate PPA for individual condition
def query_low_level_planner(failed_condition, blackboard=None, lifted_template=None):
    """Query LLM for PPA (Post-condition → Action + Pre-conditions).
    lifted_template=(action_str, pre_strs)이 주어지면 binding 모드 (? 값만 채움)."""
    available_actions = bt_module.CUSTOM_ACTION_NODES
    available_conditions = bt_module.CUSTOM_CONDITION_NODES

    actions_desc = _format_node_list(available_actions)
    conditions_desc = _format_node_list(available_conditions)

    world_json = ""
    if blackboard:
        wv = WorldView(blackboard)
        if wv.is_ready():
            world_json = wv.format_json()
            # print(f"[DEBUG world_json]\n{world_json}\n")

    if lifted_template is not None:
        lt_action, lt_pre = lifted_template
        prompt = f"""### TASK
    Fill ? variables in this PPA template using ONLY the current world state (Markovian).

    ### TEMPLATE
    Failed condition: {failed_condition}
    Action: {lt_action}
    Pre-conditions: {lt_pre}

    ### CURRENT WORLD STATE (JSON)
    {world_json}

    ### CRITICAL CONSTRAINTS (MUST satisfy — invalid binding will fail at runtime)
    1. **REACH VALIDATION**: ?C MUST appear in the action's robot can_reach list (see robots[R].can_reach in world JSON). NEVER pick a cell outside that list.
    2. **ROBOT VALIDATION**: ?R MUST be a robot whose can_reach list includes the relevant cell.
    3. **PRE-CONDITIONS MAY BE FALSE**: pre-conditions like ItemAt(?C) can currently be false. PA-BT recursion will satisfy them later — that's expected.
    4. **CELL CHOICE HEURISTIC**: among valid candidates (in can_reach), prefer the cell closest to the item's current location for efficient handoff.

    ### EXAMPLES
    [Valid] R10.can_reach = [2,2, 2,3, 3,2, 3,3]. box at 3,3. Failed: IsHolding(item_id=box, robot_id=R10).
      → {{"action": "Pick(robot_id=R10)", "pre_conditions": ["ItemAt(item_id=box, cell_id=3,3)", "IsRobotAt(cell_id=3,3, robot_id=R10)"]}}
      Reason: 3,3 ∈ R10.can_reach AND box gis at 3,3 (closest).

    [INVALID — do NOT do this] R15.can_reach = [3,3, 3,4, 4,3, 4,4]. Failed: IsHolding(item_id=box, robot_id=R15).
      WRONG → {{"action": "Pick(robot_id=R15)", "pre_conditions": ["ItemAt(item_id=box, cell_id=1,1)", "IsRobotAt(cell_id=1,1, robot_id=R15)"]}}
      Reason: 1,1 ∉ R15.can_reach — R15 cannot reach (1,1). Must pick ?C from {{3,3, 3,4, 4,3, 4,4}}.

    ### OUTPUT FORMAT (JSON only, ? replaced with concrete values from can_reach)
    {{"action": "ActionName(key=value)", "pre_conditions": ["Cond(key=value)", ...]}}"""
    
    else:
        prompt = f"""### ROLE
    You provide a single PPA (Post-condition / Pre-conditions / Action) tuple for one failed condition.
    A separate PA-BT algorithm — not you — uses your tuples to build and recursively expand the behavior tree.
    Your only job: pick ONE action whose immediate effect equals the failed condition, and list its preconditions.

    ### SYSTEM PRINCIPLE
    - **Markovian preconditions**: A precondition is what the action REQUIRES, not what you can INFER. It must reference the action's target cell only. Facts about other cells, or that follow from current state, are NOT preconditions.
    - **Immediate effect = failed condition** (same predicate AND same parameters). NEVER think "eventually" or "will lead to" — that's forward planning, FORBIDDEN.
    - Pre-conditions MAY be FALSE right now. That is EXPECTED — the PA-BT algorithm (not you) will recursively establish them later.
    - Use ONLY the CURRENT world state shown in DOMAIN KNOWLEDGE. Do NOT imagine state changes from prior chain steps — each tuple is derived independently.
    - Preconditions MUST be chosen ONLY from the Available Conditions list. Do NOT invent predicates.
    - Reason concisely; once action and preconditions are decided, stop and output JSON.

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
    {{"action":"Place(robot_id=R0)","pre_conditions":["IsHolding(robot_id=R0, item_id=box)","IsRobotAt(robot_id=R0, cell_id=2,2)"]}}

    [Relay Example] IsHolding(robot_id=R14, item_id=box) FAILED. box at 0,0. R14.canReach: [3,2, 3,3, 4,2, 4,3].
    Reason: R14 cannot reach 0,0. Among R14.canReach, 3,2 is closest to box. ItemAt(box, 3,2) is DYNAMIC — recursion relays box from 0,0 to 3,2 via other robots. →
    {{"action":"Pick(robot_id=R14)","pre_conditions":["ItemAt(item_id=box, cell_id=3,2)","IsRobotAt(robot_id=R14, cell_id=3,2)"]}}

    ### OUTPUT FORMAT
    Reply STRICTLY in JSON format:
    {{
      "action": "ActionName(key=value)",
      "pre_conditions": ["Cond(key=value)", ...]
    }}
    """

    print(f"[Low-level Planner] Querying for failed condition: {failed_condition}")

    start_time = time.time()
    response = llm_provider.generate(prompt)
    end_time = time.time()

    print(f"[Low-level Planner] Response: {response}")
    print(f"[Low-level Planner] Latency: {end_time - start_time:.2f}s")

    return parse_low_level_response(response)


def expand_behavior_tree_byLLM(tree, failed_condition, agent, blackboard):
    """Main BT expansion logic (High-level + Low-level)"""
    global Simulation_start_time
    initialize_simulation_time()

    if failed_condition == "AlwaysFailure":
        user_command = blackboard.get("user_command", "")
        response = query_high_level_planner(user_command, blackboard)
        goals = response.get("goals", [])

        if not goals:
            print(f"[ERROR] No goals returned from High-level Planner")
            return tree

        goal_nodes = [create_goal_placeholder(goal, agent) for goal in goals]
        for g, node in zip(goals, goal_nodes):
            print(f"[High-level] Goal: {_node_expr_to_str(g)} -> node_id: {node.node_id}")

        control = response.get("control")
        if not control:
            print(f"[ERROR] No control node returned from High-level Planner")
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

    # Low-level: Individual condition → Generate PPA
    else:
        ancestors = _find_ancestor_conditions(tree, failed_condition)
        ppa_entry, lookup_violations = lookup_ppa_from_csv(failed_condition, ancestors=ancestors, blackboard=blackboard)

        # If not in CSV (or all entries cycled), query LLM
        if ppa_entry is None:
            import inspect
            failed_node = _find_node_by_id(tree, failed_condition)
            if failed_node:
                class_name = _node_id_to_class_name(failed_condition)
                init_params = set(inspect.signature(type(failed_node).__init__).parameters.keys()) - {'self', 'name', 'agent'}
                params = {k: getattr(failed_node, k) for k in init_params if hasattr(failed_node, k)}
                display_name = _node_expr_to_str((class_name, params))
            else:
                display_name = failed_condition

            def _cycle_feedback(violations):
                return (
                    f"\n\n### CYCLE VIOLATION — RETRY\n"
                    f"Your previous output included pre-conditions that match post-conditions "
                    f"already present as ancestors in this chain. This creates a circular "
                    f"dependency (achieving X requires X to be already true — logically impossible).\n\n"
                    f"Forbidden pre-conditions (do NOT include these in your retry): {violations}\n\n"
                    f"### INSTRUCTIONS\n"
                    f"- Re-generate the PPA tuple avoiding the forbidden pre-conditions above.\n"
                    f"- All other rules from the original task description still apply."
                )

            # 첫 LLM 호출: lookup에서 cycle 감지됐으면 그 정보 첨부
            initial_prompt = display_name + (_cycle_feedback(lookup_violations) if lookup_violations else "")
            ppa_entry = query_low_level_planner(initial_prompt, blackboard)
            for attempt in range(2):
                violations = _detect_cycle(failed_condition, ppa_entry.get("pre_conditions", []), ancestors)
                if not violations:
                    break
                print(f"[CYCLE DETECTED] pre violations: {violations}. Retry {attempt+1}/2")
                ppa_entry = query_low_level_planner(display_name + _cycle_feedback(violations), blackboard)
            # Save to CSV
            if ppa_entry.get("action"):
                save_ppa_to_csv(failed_condition, ppa_entry)
        else:
            print(f"[CSV] Found: {failed_condition} -> {ppa_entry['action']}")

        if ppa_entry and ppa_entry.get("action"):
            import inspect
            failed_node = _find_node_by_id(tree, failed_condition)
            post_params = {}
            if failed_node:
                init_params = set(inspect.signature(type(failed_node).__init__).parameters.keys()) - {'self', 'name', 'agent'}
                post_params = {k: getattr(failed_node, k) for k in init_params if hasattr(failed_node, k)}
            ppa_bt = generate_ppa_bt(failed_condition, ppa_entry, agent, post_params)
            tree = replace_node_with_ppa_bt(tree, failed_condition, ppa_bt)

            if failed_condition in blackboard:
                del blackboard[failed_condition]
        else:
            print(f"[WARNING] No action for: {failed_condition}")

    save_tree_as_xml(tree, get_output_path(agent))

    return tree


def create_goal_placeholder(goal, agent):
    """Create a placeholder condition node (will be expanded later)
    goal: (name, params) tuple from parser"""
    name, params = goal
    condition_class = getattr(bt_module, name)
    node = condition_class(name, agent, **params)
    node.node_id = _make_node_id(name, params)
    return node


def get_output_path(agent):
    """Generate output file path for XML"""
    output_dir = config.get('scenario', {}).get('result_path', 'results')
    date_folder = datetime.datetime.now().strftime("%Y-%m-%d")
    simulation_folder = os.path.join(output_dir, date_folder, Simulation_start_time)
    os.makedirs(simulation_folder, exist_ok=True)

    current_time = datetime.datetime.now().strftime("%H-%M-%S")
    agent_name = config.get('agent', {}).get('namespaces', 'default_agent')
    if agent_name.startswith('/'):
        agent_name = agent_name.lstrip('/')
    filename = f"{agent_name}_{current_time}.xml"

    return os.path.join(simulation_folder, filename)


def parse_high_level_response(response):
    """Parse High-level Planner JSON response → Termination + Goals + Control"""
    import json
    termination = None
    goals = []
    control = None

    if not response:
        return {"termination": termination, "goals": goals, "control": control}

    try:
        data = json.loads(response)
        if data.get("termination"):
            termination = _parse_node_expr(data["termination"])
        if data.get("goals"):
            goals = [_parse_node_expr(g) for g in data["goals"]]
        if data.get("control"):
            name, _ = _parse_node_expr(data["control"])
            if name in BTNodeList.CONTROL_NODES:
                control = name
    except json.JSONDecodeError:
        print(f"[ERROR] Failed to parse High-level JSON: {response}")

    return {"termination": termination, "goals": goals, "control": control}


def parse_low_level_response(response):
    """Parse Low-level Worker response → PPA (Action + Pre_conditions)
    Action and pre_conditions are returned as (name, params) tuples."""
    action = None
    pre_conditions = []

    if not response:
        return {"action": action, "pre_conditions": pre_conditions}

    import json
    try:
        data = json.loads(response)
        if data.get("action") and str(data["action"]).lower() != "none":
            action = _parse_node_expr(data["action"])
        if data.get("pre_conditions") and str(data["pre_conditions"]).lower() != "none":
            if isinstance(data["pre_conditions"], list):
                pre_conditions = [_parse_node_expr(c) for c in data["pre_conditions"]]
            else:
                pre_conditions = [_parse_node_expr(data["pre_conditions"])]
    except json.JSONDecodeError:
        print(f"[ERROR] Failed to parse Low-level JSON: {response}")

    if action is None:
        print(f"[Low-level Planner] NO ACTION")

    return {
        "action": action,
        "pre_conditions": pre_conditions,
    }



def save_ppa_to_csv(failed_condition, ppa_entry, csv_path=None):
    """post 단위 dedup. grounded answer를 추상패턴(?로 치환)으로 저장.
    IsCollisionFree는 일회성 충돌 회피라 캐싱 안 함."""
    if failed_condition.startswith("IsCollisionFree"):
        print(f"[CSV] Skipped (collision-avoidance, not cached): {failed_condition}")
        return
    if csv_path is None:
        csv_path = config.get('scenario', {}).get('ppa_library_path', 'ppa_library.csv')

    existing = set()
    try:
        with open(csv_path, 'r') as f:
            reader = csv.reader(f, delimiter='|')
            next(reader)
            for row in reader:
                if row:
                    existing.add(row[0])
    except Exception as e:
        print(f"[CSV] Read error: {e}")

    if failed_condition in existing:
        print(f"[CSV] Already exists: {failed_condition}")
        return

    action_raw = ppa_entry["action"]
    pre_conds_raw = ppa_entry.get("pre_conditions", [])

    # Lifting: grounded → abstract pattern
    # - IsHolding row: pre의 cell_id → ?C
    # - ItemAt row: action/pre의 robot_id → ?R
    def _sub(item, key, var):
        if isinstance(item, tuple) and key in item[1]:
            return (item[0], {**item[1], key: var})
        return item
    if failed_condition.startswith("IsHolding_"):
        pre_conds_raw = [_sub(p, 'cell_id', '?C') for p in pre_conds_raw]
    elif failed_condition.startswith("ItemAt_"):
        action_raw = _sub(action_raw, 'robot_id', '?R')
        pre_conds_raw = [_sub(p, 'robot_id', '?R') for p in pre_conds_raw]

    action_str = _node_expr_to_str(action_raw) if isinstance(action_raw, tuple) else (action_raw or "")
    pre_strs = [_node_expr_to_str(p) if isinstance(p, tuple) else p for p in pre_conds_raw]
    new_row = [failed_condition, action_str] + pre_strs

    try:
        with open(csv_path, 'a', newline='') as f:
            writer = csv.writer(f, delimiter='|')
            writer.writerow(new_row)
        print(f"[CSV] Saved lifted PPA: {failed_condition} -> {action_str}")
    except Exception as e:
        print(f"[CSV] Write error: {e}")


def lookup_ppa_from_csv(failed_condition, csv_path=None, ancestors=None, blackboard=None):
    """B-1: cycle row skip + 추상패턴(?) 발견 시 LLM binding으로 ? 값 채움."""
    if csv_path is None:
        csv_path = config.get('scenario', {}).get('ppa_library_path', 'ppa_library.csv')
    anc_set = set(ancestors or [])

    try:
        with open(csv_path, 'r') as f:
            reader = csv.reader(f, delimiter='|')
            next(reader)
            for row in reader:
                if row and row[0] == failed_condition:
                    pre_cells = row[2:]
                    action = _parse_node_expr(row[1]) if row[1] else None
                    pre_conds = [_parse_node_expr(c.strip()) for c in pre_cells if c.strip()]

                    # 추상패턴(?) 검사 → LLM binding 호출
                    def _has_q(item):
                        return isinstance(item, tuple) and any('?' in str(v) for v in item[1].values())
                    if _has_q(action) or any(_has_q(p) for p in pre_conds):
                        action_str = _node_expr_to_str(action) if isinstance(action, tuple) else str(action)
                        pre_strs_lifted = [_node_expr_to_str(p) if isinstance(p, tuple) else str(p) for p in pre_conds]
                        print(f"[CSV] Lifted pattern hit, binding via LLM: {failed_condition}")
                        bound = query_low_level_planner(failed_condition, blackboard,
                                                       lifted_template=(action_str, pre_strs_lifted))
                        action = bound.get("action")
                        pre_conds = bound.get("pre_conditions", [])

                    violations = _detect_cycle(failed_condition, pre_conds, ancestors)
                    if violations:
                        print(f"[CSV] Skipping cyclic entry: {failed_condition} -> {row[1]} (violations: {violations})")
                        return None, violations
                    return {"action": action, "pre_conditions": pre_conds}, []
    except:
        pass
    return None, []

# Algorithm 4: GeneratePPA_BT Function
def generate_ppa_bt(post_condition, ppa_fail_entry, agent, post_params=None):
    if post_condition == "AlwaysFailure" and ppa_fail_entry.get("post_condition"):
        post_condition = ppa_fail_entry["post_condition"]

    # Create ReactiveFallback Node
    reactive_fallback = ReactiveFallback("ReactiveFallback", children=[])

    # Initialize Seqeunce Node
    reactive_sequence = None

    # action/pre_conditions: (name, params) tuple 또는 기존 string 호환
    action_entry = ppa_fail_entry["action"]
    if isinstance(action_entry, tuple):
        action_name, action_params = action_entry
    elif action_entry:
        action_name, action_params = action_entry, {}
    else:
        action_name, action_params = None, {}

    pre_conditions = ppa_fail_entry.get("pre_conditions", [])

    # Check if Pre-conditions exist
    if action_name:
        if pre_conditions:
            reactive_sequence = ReactiveSequence("ReactiveSequence", [])
            for pre_cond in pre_conditions:
                if isinstance(pre_cond, tuple):
                    cond_name, cond_params = pre_cond
                else:
                    cond_name, cond_params = pre_cond, {}
                condition_class = getattr(bt_module, cond_name)
                condition_node = condition_class(cond_name, agent, **cond_params)
                condition_node.node_id = _make_node_id(cond_name, cond_params)
                reactive_sequence.children.append(condition_node)

            action_class = getattr(bt_module, action_name)
            action_node = action_class(action_name, agent, **action_params)
            reactive_sequence.children.append(action_node)
        else:
            action_class = getattr(bt_module, action_name)
            reactive_sequence = action_class(action_name, agent, **action_params)

    # Add Post-condition Node to ReactiveFallback
    # post_condition이 node_id 형태일 수 있으므로 클래스 이름 추출
    post_class_name = _node_id_to_class_name(post_condition)
    condition_class = getattr(bt_module, post_class_name)
    condition_node = condition_class(post_class_name, agent, **(post_params or {}))
    condition_node.node_id = post_condition
    # action이 있을 때만 set_expanded (액션이 생성되었으므로)
    if ppa_fail_entry.get("action"):
        condition_node.set_expanded()
    reactive_fallback.children.append(condition_node)
    # Add Sequence only if it exists (not None)
    if reactive_sequence:
        reactive_fallback.children.append(reactive_sequence)

    return reactive_fallback


# Algorithm 5: ReplaceNodeWithPPA_BT Function
def replace_node_with_ppa_bt(tree, failed_condition, ppa_bt):
    if getattr(tree, 'node_id', tree.name) == failed_condition:
        if getattr(tree, 'is_expanded', False):
            print(f"[DEBUG] Skipping expanded node: {failed_condition}")
        else:
            print(f"[DEBUG] Replacing node: {failed_condition}")
            return ppa_bt

    if hasattr(tree, "children"):
        new_children = []
        for child in tree.children:
            new_child = replace_node_with_ppa_bt(child, failed_condition, ppa_bt)
            new_children.append(new_child)
        tree.children = new_children

    return tree


# Utility: SaveTreeAsXML Function
def save_tree_as_xml(tree, file_path):
    file_path = os.path.normpath(file_path) # Adjust for OS
    action_nodes = set()
    condition_nodes = set()
    collect_node_definitions(tree, action_nodes, condition_nodes)

    # Create the root element for Groot2
    root = ET.Element("root", {"BTCPP_format": "4"})
    behavior_tree = ET.SubElement(root, "BehaviorTree", {"ID": "main_tree"})
    behavior_tree.append(node_to_xml(tree))

    # Add TreeNodesModel
    tree_nodes_model = ET.SubElement(root, "TreeNodesModel")
    for action in sorted(action_nodes):
        ET.SubElement(tree_nodes_model, "Action", {"ID": action})
    for condition in sorted(condition_nodes):
        ET.SubElement(tree_nodes_model, "Condition", {"ID": condition, "editable": "true"})

    # Generate pretty XML string
    xml_str = ET.tostring(root, encoding="UTF-8")
    parsed_xml = minidom.parseString(xml_str)
    pretty_xml = parsed_xml.toprettyxml(indent="  ", newl="\n")

    # Adjust line breaks after specific tags
    final_xml = adjust_line_breaks(pretty_xml)

    # Save to file
    with open(file_path, "w", encoding="UTF-8") as f:
        f.write(final_xml)


# For SaveTreeAsXML Function: BT node into an xml element
def node_to_xml(node, visited=None):
    if visited is None:
        visited = set()

    # Prevent circular reference
    if id(node) in visited:
        return None
    visited.add(id(node))

    # Create XML Element
    node_id = getattr(node, 'node_id', None)
    attribs = {'node_id': node_id} if node_id and node_id != node.name else {}
    element = ET.Element(node.name, attribs)
    if hasattr(node, "children"):
        for child in node.children:
            child_xml = node_to_xml(child, visited)
            if child_xml is not None:
                element.append(child_xml)
    return element


# For SaveTreeAsXML Function: Post-processing the xml structure
def adjust_line_breaks(pretty_xml):
    """Add specific line breaks after </BehaviorTree> and </TreeNodesModel>."""
    lines = pretty_xml.splitlines()
    adjusted_lines = []
    for line in lines:
        adjusted_lines.append(line)
        if line.strip() in {"</BehaviorTree>", "</TreeNodesModel>"}:
            adjusted_lines.append("")  # Add an extra blank line
    return "\n".join(adjusted_lines)


# For SaveTreeAsXML Function: Distinguish between Action nodes and Condition nodes
def collect_node_definitions(tree, action_set, condition_set):
    """Collect unique Action and Condition node IDs based on BTNodeList."""
    if tree.name in BTNodeList.CONDITION_NODES:
        condition_set.add(tree.name)
    elif tree.name in BTNodeList.ACTION_NODES:
        action_set.add(tree.name)

    if hasattr(tree, "children"):
        for child in tree.children:
            collect_node_definitions(child, action_set, condition_set)


# Find failed condition
def find_failed_conditions(blackboard):
    """
    Find failed conditions from the agent's behavior tree blackboard.
    """
    failed_conditions = []
    for node_name, info in blackboard.items():
        # info가 딕셔너리인지 확인
        if isinstance(info, dict):
            # 키가 없을 때 기본값을 반환하도록 get() 메서드 사용
            status = info.get('status', None)
            is_expanded = info.get('is_expanded', None)  # 기본값은 True로 설정
            if status == Status.FAILURE and is_expanded == False:
                failed_conditions.append(node_name)
    return failed_conditions
