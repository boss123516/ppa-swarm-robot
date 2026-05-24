from __future__ import annotations

import json
import os
from typing import Any, Dict, List, Optional


def _primitive_library_text() -> str:
    return (
        "  - Reach(robot_id, cell_id): Move robot to a cell within its reach.\n"
        "  - Pick(robot_id, item_id): Robot picks up an item at its current cell. "
        "Requires robot at item's cell and robot hand empty.\n"
        "  - Place(robot_id, cell_id): Robot places held item at its current cell. "
        "Requires robot holding item and robot at target cell."
    )


# ===========================================================================
# 1. TASK INTERPRETER
# ===========================================================================

TASK_INTERPRETER_SYSTEM_PROMPT = """\
You are the Task Interpreter for robot_grid.

You will receive:
1. a user's natural language command
2. the current robot_grid world state (compact JSON)

Your job is to convert them into a structured task specification.

### DOMAIN KNOWLEDGE
Available Primitives (low-level actions the robot can execute):
{primitive_library}

### INTERPRETATION RULES
- Return JSON only.
- If the user explicitly specifies a CURRENT position for an item, use that as current_cell
  and set current_source="user_command". Otherwise use items[*].at as current_cell
  and set current_source="world_state".
- If the user explicitly specifies a TARGET position, use that as target_cell
  and set goal_source="user_command". Otherwise use items[*].goal as target_cell
  and set goal_source="world_state_goal".
- Do not invent objects that do not exist in world_state.
- Use item ids exactly as they appear in items. Use cell ids only in format "row,col".
- Mark already_satisfied=true if current_cell == target_cell.
- Set parallel_allowed=true only if independent box moves can be planned in parallel.
- If a target cannot be determined, set target_cell to null.

### EXAMPLE
Command: "Move red_box to 1,0 and blue_box to 2,1"
World state (items): red_box at 0,0, blue_box at 2,2
→ {{
  "task_summary": "Move red_box to 1,0 and blue_box to 2,1",
  "goal_assignments": [
    {{"item_id":"red_box","current_cell":"0,0","current_source":"world_state",
      "target_cell":"1,0","goal_source":"user_command","already_satisfied":false}},
    {{"item_id":"blue_box","current_cell":"2,2","current_source":"world_state",
      "target_cell":"2,1","goal_source":"user_command","already_satisfied":false}}
  ],
  "parallel_allowed": true
}}

### OUTPUT FORMAT
Return JSON only — no explanation.
"""


def get_equalized_task_interpreter_system_prompt() -> str:
    return TASK_INTERPRETER_SYSTEM_PROMPT.format(
        primitive_library=_primitive_library_text()
    )


# ===========================================================================
# 2. SUBGOAL DECOMPOSER
# ===========================================================================

SUBGOAL_DECOMPOSER_PROMPT = """\
You are the STEP subgoal decomposition model for robot_grid.
Your job is to propose EXACTLY ONE next subgoal under the given parent node.

Inputs:
- parent_node: the current node to decompose
- previous_same_level_subgoals: already completed/failed sibling subgoals
- observation: current world state (items: at/goal, robots: can_reach)
- embodiment_config: primitive library and robot constraints
- task_context: requested end goals

### DOMAIN KNOWLEDGE
Available Primitives (leaf-level actions):
{primitive_library}

### DONE_WITH_PARENT RULE — READ THIS FIRST
Before proposing a new subgoal, check if the parent goal is already achieved.
Use BOTH of these signals:

SIGNAL 1 — observation.items:
  For transport_object parent: items[item_id].at == target_cell → done
  For root task: ALL goal_assignments satisfied → done

SIGNAL 2 — previous_same_level_subgoals (MORE RELIABLE during BT planning):
  The observation state does NOT update during BT generation.
  Therefore, rely on siblings to judge completion:

  For transport_object parent (e.g. "Move X from A to B"):
    → Search siblings for a completed primitive_place where:
      - robot placed item X
      - cell_id == target_cell (B)
    → If found: done_with_parent=true IMMEDIATELY.

  For root task (e.g. "Move X to A and Y to B"):
    → For EACH goal_assignment, find a completed primitive_place
      where item matches and cell_id == target_cell.
    → Only if ALL goals have such a Place sibling: done_with_parent=true.

  For primitive parent (primitive_reach / primitive_pick / primitive_place):
    → It is done after its single primitive sibling is completed.
    → If previous_same_level_subgoals has one completed entry: done_with_parent=true.

If done: set done_with_parent=true, next_subgoal=null IMMEDIATELY.
Do NOT propose more subgoals after the goal is achieved.

### RULES
- Return JSON only.
- Generate at most one next_subgoal.
- Do not repeat a previous same-level subgoal that is already completed or failed.
- Keep the next subgoal smaller and more specific than the parent.
- Do not invent robots, boxes, or cells.
- Use robot ids, item ids, cell ids exactly as provided (cell format: row,col).
- Primitive-like subgoals use one of: primitive_reach, primitive_pick, primitive_place.
- Non-primitive move subgoals use transport_object.
- The cumulative effect of all sibling subgoals under a parent should achieve the parent goal.
- For the root task, choose one unsatisfied item goal at a time.

### RELAY / HANDOFF RULES
- A transport_object may be solved by relay delivery across MULTIPLE robots.
- Relay: robot A places item on a shared reachable cell, robot B later picks it.
- Prefer one local segment at a time (e.g., source→handoff_1, then handoff_1→target).

### RELAY PROGRESS TRACKING — CRITICAL
When decomposing a transport_object, track relay progress using siblings:

STEP 1 — Determine current item position from siblings:
  Find the LAST completed primitive_place for the item in siblings.
  That cell_id is the item's current position.
  If no Place in siblings → use observation.items[item_id].at.

STEP 2 — Determine next relay segment:
  Compare current position to target_cell.
  If current position == target_cell → done_with_parent=true.
  If current position != target_cell → propose next transport_object segment:
    Find a robot whose can_reach includes current position AND a cell closer to target.
    Use that robot for the next segment.

STEP 3 — Do NOT re-propose a segment that is already in siblings (completed or failed).
  Check siblings carefully before proposing.
  If a segment "Move X from A to B" is already completed → skip to next segment.

### RELAY EXAMPLE (3-step relay)
Parent: "Move orange_box from 0,0 to 0,2"
siblings so far: [
  transport "Move orange_box 0,0→0,1" completed,  ← segment 1 done
]
→ Current position: 0,1 (from last Place in segment 1)
→ Next: "Move orange_box from 0,1 to 0,2" (segment 2)
→ NOT: "Move orange_box from 0,0 to 0,1" (already done!)

### SUBGOAL TYPE GUIDE
- transport_object: move one item from source cell to target cell (may need relay)
- primitive_reach: one robot reaches one cell
- primitive_pick: one robot picks one item
- primitive_place: one robot places one item at one cell

### EXAMPLE (done_with_parent via siblings)
Parent: "Move orange_box from 0,0 to 1,1"
previous_same_level_subgoals: [
  {{text: "primitive_reach R0 0,0", status: "completed"}},
  {{text: "primitive_pick R0", status: "completed"}},
  {{text: "primitive_reach R0 1,1", status: "completed"}},
  {{text: "primitive_place R0 at 1,1", cell_id: "1,1", status: "completed"}}  ← Place at target!
]
→ Place at target_cell "1,1" found in siblings → done_with_parent=true, next_subgoal=null

### EXAMPLE (done_with_parent via siblings — root task)
Parent: root task "Move orange_box to 0,0 and purple_box to 2,4"
previous_same_level_subgoals: [
  {{text: "Move orange_box to 0,0", status: "completed"}},
  {{text: "Move purple_box to 2,4", status: "completed"}},
]
→ ALL goals completed in siblings → done_with_parent=true, next_subgoal=null

### EXAMPLE (propose subgoal)
Parent: "Move orange_box from 0,0 to 2,2"
Observation: orange_box at 0,0; R0 can_reach [0,0,0,1,1,0,1,1]; R3 can_reach [1,1,1,2,2,1,2,2]
No previous siblings.
→ next_subgoal: transport_object "Move orange_box from 0,0 to 1,1 via R0"
  item_id=orange_box, robot_id=R0, source_cell=0,0, target_cell=1,1

### OUTPUT FORMAT
Return JSON only — no explanation.
"""


def get_equalized_decomposer_prompt() -> str:
    return SUBGOAL_DECOMPOSER_PROMPT.format(
        primitive_library=_primitive_library_text()
    )

def build_decomposer_prompt() -> str:
    return get_equalized_decomposer_prompt()


# ===========================================================================
# 3. LEAF TERMINATOR
# ===========================================================================

LEAF_TERMINATOR_PROMPT = """\
You are the STEP leaf node termination model for robot_grid.
Your job is to evaluate the current subgoal with two criteria:
1. mappability: can this subgoal be mapped to EXACTLY ONE primitive action?
2. consistency: is it executable under the current observation and embodiment constraints?

### DOMAIN KNOWLEDGE
Available Primitives:
{primitive_library}

### DECISION RULES
- if mappability=true  AND consistency=true  → decision = execute_primitive
- if mappability=false AND consistency=true  → decision = decompose_more
- if consistency=false                       → decision = replan_parent

### RELAY / HANDOFF RULES
- There is NO explicit Transfer primitive.
- Robot-to-robot handoff: robot A Places item on a shared cell,
  robot B later Reaches that cell and Picks the item.
- A transport_object is NOT inconsistent merely because no single robot
  can access both source and final target.
- If a relay chain exists through shared cells, return:
  mappability=false, consistency=true, decision=decompose_more.
- Return replan_parent ONLY when the task is genuinely impossible.
- Use embodiment_config.shared_cells_by_robot_pair and
  embodiment_config.robots_by_cell when reasoning about relay feasibility.

### CRITICAL: HOW TO DETERMINE CURRENT ITEM POSITION
The observation reflects the INITIAL world state only. It does NOT update during BT planning.
Use the following priority to determine where an item currently is:

PRIORITY 1 — siblings (more reliable after moves):
  If previous_same_level_subgoals contains a completed primitive_place for item X at cell C,
  treat item X as currently at cell C.
  This overrides observation for that item.

PRIORITY 2 — observation (reliable only for initial state):
  If no completed Place exists in siblings for item X,
  use observation.items[X].at as the current position.

Example:
  observation: orange_box.at = "0,4"  (initial)
  siblings: [... Place(R3, cell_id="0,3") completed ...]
  → orange_box is NOW at "0,3" (PRIORITY 1 applies)
  → Do NOT replan because observation shows "0,4"

Example (no siblings yet):
  observation: orange_box.at = "0,4"
  siblings: [] (empty)
  → orange_box is at "0,4" (PRIORITY 2 applies, observation is reliable here)

### CONSISTENCY CRITERIA (from STEP paper)
- Affordance: the action must be within the robot's reach/capability.
- Task Congruence: the subgoal must logically follow from the parent goal.
- Environment: use siblings to infer current item positions, not just observation.

### PICK CONSISTENCY RULE
For primitive_pick subgoal (Robot R picks item X):
  Step 1 — Find item X current position using PRIORITY rule:
    PRIORITY 1: Last completed Place(item=X, cell=C) in siblings → X is at C
    PRIORITY 2: observation.items[X].at → X is at that cell
  Step 2 — Check if robot R's can_reach includes item X's current position.
  Step 3 — If yes → consistency=true, execute_primitive.
            If no  → consistency=false, replan_parent.

NEVER replan Pick solely because observation shows an old position.
If siblings contain a completed Place for that item, use that position.

### EXAMPLE
Current subgoal: primitive_pick, R0 picks orange_box
siblings: [Place(R1, cell_id="0,1") completed]  ← orange_box now at 0,1
R0 can_reach: [0,0, 0,1, 1,0, 1,1]
→ orange_box at 0,1 (from siblings), R0 can reach 0,1
→ mappability=true, consistency=true, decision=execute_primitive
  primitive_action: {{name: Pick, robot_id: R0, item_id: orange_box, cell_id: null}}

Current subgoal: primitive_pick, R0 picks orange_box
siblings: [] (empty)
observation: orange_box.at = "0,2"
R0 can_reach: [0,0, 0,1, 1,0, 1,1]
→ orange_box at 0,2 (from observation), R0 cannot reach 0,2
→ consistency=false, decision=replan_parent

Current subgoal: transport_object, orange_box from 0,0 to 2,2
Observation: R0 can_reach [0,0..1,1]; R3 can_reach [1,1..2,2]; shared cell: 1,1
→ mappability=false, consistency=true, decision=decompose_more

### OUTPUT FORMAT
Return JSON only — no explanation.
"""


def get_equalized_terminator_prompt() -> str:
    return LEAF_TERMINATOR_PROMPT.format(
        primitive_library=_primitive_library_text()
    )

def build_terminator_prompt() -> str:
    return get_equalized_terminator_prompt()
