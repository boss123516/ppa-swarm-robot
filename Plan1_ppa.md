# Plan 1-PPA — PPA-style Identical BT Revision

## Date

2026-05-05

## Goal

This document defines the next revision direction for the `swarm-robot-bt` project.

The previous `Plan1_free.md` focused on cleaning up the free-form identical BT pipeline:

- identical BT structure
- removal of `ReturnHome` from the high-level BT
- dynamic grid support
- cycle-level synchronization
- occupancy-aware next-zone selection

This `Plan1_ppa.md` extends that direction toward a **PPA-style identical BT**.

The main goal is not to implement a full online PPA planner.  
Instead, the goal is to reformulate the existing free-form `ProblemSolvingBT` into a **PPA-style Post-condition / Pre-condition / Action subtree**, and then synthesize an identical BT from multiple PPA-style instance BTs.

---

## 1. Core Position

### 1.1 What this revision is

This revision aims to build:

```text
PPA-style instance BTs
        ↓
LLM-based common structure extraction
        ↓
PPA-style IdenticalBT
        ↓
shared execution by all robots
```

The final runtime artifact should be a shared identical BT.

Each robot executes the same BT with its own local blackboard.

### 1.2 What this revision is not

This revision does **not** aim to build a fully online PPA planner.

We do not initially support:

- runtime LLM calls for every failed condition
- runtime BT expansion
- full precondition-graph allocation
- full multi-robot helper allocation for every failed precondition
- dense-object priority reasoning
- complete dummy-cube rearrangement in highly crowded grids

These can be future extensions.

---

## 2. Important Caution about A*

A* may be used in the first implementation, but its role must be described carefully.

### 2.1 Initial use

A* can be used as an **instance/demo generation aid**.

For example, A* can generate a feasible cube-level path such as:

```text
C1: 1 → 6 → 11 → 16
```

This path can then be converted into PPA-style instance BTs.

### 2.2 Open design point

However, we do **not** assume that the final PPA-style pipeline must depend on A* global plans.

The use of A* as a global plan provider is still an open design point.

Current position:

```text
A* is useful for initial tests and instance generation.
A* is not claimed as the final runtime planner.
The final runtime artifact should be the synthesized identical BT.
```

### 2.3 Research-safe explanation

Use the following wording:

```text
A* is used only to generate feasible demonstration instances.
The runtime policy is represented by an identical PPA-style BT shared by all robots.
```

Avoid saying:

```text
PPA completely replaces A*.
```

That is not proven in the current implementation.

---

## 3. Important Caution about LLM Input

The LLM must **not** be given the final identical BT structure directly.

### 3.1 Why

If the final identical BT is directly given to the LLM, then the result looks hand-designed rather than synthesized.

The goal is to test whether the LLM can infer a common BT structure from multiple instance-level demonstrations.

### 3.2 Correct LLM role

The LLM should receive:

```text
multiple PPA-style instance BTs
```

and infer:

```text
a shared PPA-style identical BT
```

The instance BTs act as hints or demonstrations.

They should not simply contain the final answer.

### 3.3 LLM should not

The LLM should not:

- receive the final identical BT template
- receive hardcoded final common structure
- directly assign robot-specific tasks at runtime
- perform runtime allocation
- perform runtime replanning
- expand BTs during execution

### 3.4 LLM should

The LLM should:

- observe PPA-style instance BTs
- extract common structure
- replace hardcoded robot/cube/zone values with blackboard variables
- generate an identical BT skeleton under a fixed node contract

---

## 4. From Free-form BT to PPA-style BT

### 4.1 Existing free-form structure

The previous free-form `ProblemSolvingBT` was close to a direct action sequence:

```xml
<Sequence>
  <SelectContributableCube/>
  <AllocationCheck/>
  <Reach zone="{cube_current_zone}"/>
  <Pick cube="{target_cube}"/>
  <Reach zone="{closer_zone}"/>
  <Place cube="{target_cube}" zone="{closer_zone}"/>
</Sequence>
```

This works as a relay-style execution tree, but the structure does not explicitly show:

- post-condition
- pre-condition
- failed-condition handling
- blocking-object handling

### 4.2 Target PPA-style structure

The new `ProblemSolvingBT` should be represented as:

```text
Post-condition:
  Is the target cube already at the closer zone?

If not:
  Satisfy required preconditions.
  Then execute the action.
```

Basic form:

```xml
<ReactiveFallback>
  <ItemAt cube="{target_cube}" zone="{closer_zone}"/>
  <ReactiveSequence>
    <EnsureCubeIsHeld/>
    <EnsureRobotAtCloserZone/>
    <EnsureCloserZonePlaceable/>
    <Place cube="{target_cube}" zone="{closer_zone}"/>
  </ReactiveSequence>
</ReactiveFallback>
```

---

## 5. Target Identical BT Structure

The high-level identical BT should keep the existing decentralized coordination layer.

```text
Root
└── ReactiveFallback
    ├── AllGoalsSatisfied
    └── ReactiveSequence
        ├── UpdateSimState
        ├── SelectContributableCube
        ├── AllocationCheck
        └── PPA_MoveCubeToCloserZone
```

The PPA-style `ProblemSolvingBT` should be:

```text
PPA_MoveCubeToCloserZone
└── ReactiveFallback
    ├── ItemAt(target_cube, closer_zone)
    └── ReactiveSequence
        ├── EnsureCubeIsHeld
        ├── EnsureRobotAtCloserZone
        ├── EnsureCloserZonePlaceable
        └── Place(target_cube, closer_zone)
```

A possible expanded form:

```text
EnsureCubeIsHeld
└── ReactiveFallback
    ├── IsHolding(target_cube)
    └── ReactiveSequence
        ├── EnsureRobotAtCubeZone
        └── Pick(target_cube)

EnsureRobotAtCubeZone
└── ReactiveFallback
    ├── RobotAt(cube_current_zone)
    └── Reach(cube_current_zone)

EnsureRobotAtCloserZone
└── ReactiveFallback
    ├── RobotAt(closer_zone)
    └── Reach(closer_zone)

EnsureCloserZonePlaceable
└── ReactiveFallback
    ├── ZoneFree(closer_zone)
    └── ResolveBlockingObject(closer_zone)
```

---

## 6. Contribution and Allocation

### 6.1 Base direction

The existing free-form contribution and allocation structure should be reused as much as possible.

Initial contribution remains:

```text
Can this robot move the target cube from its current zone to the selected closer zone?
```

Initial allocation remains:

```text
If multiple robots can contribute to the same move, choose one robot using deterministic rules.
```

For example:

```text
lower robot_id wins
```

or another deterministic tie-break rule.

### 6.2 Why contribution may need to expand

In a PPA-style structure, contribution may not be limited to moving the target cube.

A robot may also contribute by satisfying a failed precondition.

Example:

```text
C1 needs to move from zone 1 to zone 6.
zone 6 is occupied by a dummy cube D.
```

Then the original target move requires:

```text
ZoneFree(6)
```

If another nearby robot can move D away, then that robot contributes to the task by satisfying a precondition.

This means contribution can be generalized as:

```text
Direct contribution:
  Move target_cube to closer_zone.

Precondition-level contribution:
  Resolve a failed condition needed for the target move.
```

### 6.3 Initial decision

For the first implementation, do not fully change the contribution/allocation layer.

The first version should keep the free-form style contribution:

```text
target cube mover selection
```

Then the allocated robot handles the PPA-style precondition checks inside its own `ProblemSolvingBT`.

The expanded contribution definition should be documented as a future extension.

---

## 7. Allocation and PPA Check Ordering

The most important design issue is the order between:

```text
Allocation
```

and:

```text
PPA precondition check
```

There are two major directions.

---

### 7.1 Option A — Allocation First, then PPA Check

This is the recommended initial direction.

Flow:

```text
1. SelectContributableCube uses the existing free-form contribution logic.
2. AllocationCheck selects the target mover.
3. The allocated robot executes PPA_MoveCubeToCloserZone.
4. Inside the PPA subtree, ZoneFree(closer_zone) is checked.
5. If ZoneFree fails, blocking resolution is triggered.
```

This option preserves the current framework.

It allows the PPA structure to be added without rewriting the entire multi-robot allocation system.

---

### 7.2 Option A-1 — Local Self-resolution

This is the first implementation target.

Example:

```text
Robot 4 is allocated to move C1 from zone 1 to zone 6.

Robot 4 checks:
  ZoneFree(6)?

If false:
  Robot 4 clears the blocking object first.
  Then Robot 4 retries the original target move.
```

Possible behavior:

```text
1. Robot 4 tries to move C1 to zone 6.
2. ZoneFree(6) fails.
3. If Robot 4 is holding C1, place C1 back at the original zone.
4. Robot 4 picks the blocking cube at zone 6.
5. Robot 4 places the blocking cube at a temporary zone.
6. Robot 4 picks C1 again.
7. Robot 4 places C1 at zone 6.
```

Advantages:

- minimal change to existing free-form code
- easy to test first
- shows PPA-style precondition handling
- does not require helper robots yet
- does not require parallel subtask allocation yet

Disadvantages:

- one robot may perform multiple physical actions inside one decision cycle
- action duration becomes variable
- other robots may need to wait longer
- temporary-zone selection becomes necessary
- this is not yet full multi-robot precondition-level coordination

---

### 7.3 Option A-2 — Help-request Based Precondition Contribution

This is the next extension after A-1.

Flow:

```text
1. Robot 4 is allocated to move C1 from zone 1 to zone 6.
2. Robot 4 checks ZoneFree(6).
3. ZoneFree(6) fails.
4. Robot 4 publishes a help request.
5. Nearby robots check whether they can clear the blocking object.
6. Robots that can clear the blocking object become contributors.
7. Allocation selects one helper robot.
8. The helper robot clears zone 6.
9. Robot 4 waits.
10. Once ZoneFree(6) becomes true, Robot 4 completes C1 → 6.
```

Example help request:

```json
{
  "type": "CLEAR_ZONE",
  "cycle_id": 3,
  "requester_robot_id": 4,
  "blocked_zone": 6,
  "blocking_object": "D1",
  "parent_task": {
    "target_cube": "C1",
    "from_zone": 1,
    "to_zone": 6
  },
  "status": "REQUESTED"
}
```

This makes contribution more PPA-like:

```text
A robot can contribute not only by moving the target cube,
but also by resolving a failed PPA precondition.
```

This direction is promising, but it requires:

- help request topic
- helper contribution check
- helper allocation
- requester wait state
- dependency synchronization between requester and helper
- cycle-level synchronization

Therefore, this should be treated as a future extension after A-1.

---

### 7.4 Option B — PPA Check First, then Allocation

This is more principled but not recommended for the first revision.

Flow:

```text
1. Expand the PPA preconditions before allocation.
2. Detect that ZoneFree(closer_zone) is false.
3. Create subtasks:
   - move target cube
   - clear blocking zone
4. Allocate robots over the expanded precondition graph.
```

This is theoretically more PPA-like.

However, it requires:

- expanding the PPA tree before robot assignment
- representing target move and precondition-resolution tasks together
- allocating over a precondition graph
- more complex dependency scheduling
- larger changes to the current framework

Therefore, Option B is deferred.

---

## 8. Blocking Object and Dummy Cube Information

### 8.1 Why dummy cubes must be added to the simulator

To test the PPA-style structure, the simulator must support dummy/blocking cubes.

Without dummy cubes, the PPA-style `ZoneFree` and `ResolveBlockingObject` branches cannot be meaningfully tested.

Required simulator support:

```text
1. Spawn dummy cubes at specified zones.
2. Include dummy cubes in /sim_state.
3. Distinguish task cubes from dummy/blocking cubes.
4. Allow dummy cubes to be picked and placed.
5. Allow the BT layer to query whether a zone is occupied.
```

Suggested object categories:

```text
task_cube:
  A cube with a goal zone.

dummy_cube:
  A movable cube without its own goal in the current task.
  It can block another cube's path.

blocking_object:
  Any object currently occupying the desired closer_zone.
  This may initially refer only to dummy cubes.
```

### 8.2 Important research setting

Dummy-cube information should not be treated as always-available global planning knowledge.

Instead, blocking-object information should be exposed through explicit PPA condition nodes.

For example:

```text
ZoneFree(zone)
BlockingObjectAt(zone)
ResolveBlockingObject(zone)
```

This means:

```text
The system should not freely use dummy-cube information before the relevant condition is checked.
The blocked-zone case should appear as a failed PPA precondition.
```

This helps distinguish the PPA-style approach from free-form global-state checking.

### 8.3 Initial condition nodes

Required or recommended nodes:

```text
ZoneFree(zone)
BlockingObjectAt(zone)
ResolveBlockingObject(zone)
FindTemporaryZone(blocking_object)
PickBlockingObject(blocking_object)
PlaceBlockingObject(temp_zone)
```

For the first version, these can be simplified.

For example:

```text
ResolveBlockingObject(closer_zone)
  - find the blocking cube
  - find a nearby temporary free zone
  - move the blocking cube to that temporary zone
```

If no temporary zone exists, the node may return FAILURE in the first implementation.

Dense-object handling can be deferred.

---

## 9. Synchronization Issue for A-1

Option A-1 changes action duration.

In the original free-form structure, a successful move usually means:

```text
Reach source
Pick
Reach closer_zone
Place
```

In A-1, a blocked closer zone may require:

```text
Reach source
Pick target
Check ZoneFree
Place target back
Pick blocking object
Place blocking object elsewhere
Pick target again
Place target at closer_zone
```

This means one robot can execute a much longer physical sequence in the same decision cycle.

### 9.1 Problem

If one robot performs blocking resolution while other robots finish early, the other robots may start the next decision cycle too soon.

This causes the same issue identified in the previous free-form revision:

```text
BT tick synchronization ≠ decision-cycle synchronization
```

The previous cycle-level synchronization idea is still required.

### 9.2 Required direction

The system must ensure that robots do not begin the next allocation round while another robot is still executing a longer A-1 action sequence.

The previous ideas should be reused and improved:

```text
cycle_id
execution_state
same-cycle next_move comparison
barrier before next SelectContributableCube
```

Possible execution states:

```text
IDLE
PROPOSED
ALLOCATED
EXECUTING
RESOLVING_BLOCKER
DONE
BLOCKED
WAITING_FOR_HELPER
```

For A-1, at minimum:

```text
RESOLVING_BLOCKER
```

should be treated as an active execution state.

Robots should wait while any relevant robot is in:

```text
PROPOSED
ALLOCATED
EXECUTING
RESOLVING_BLOCKER
WAITING_FOR_HELPER
```

### 9.3 Initial synchronization approach

For the first implementation, use a conservative barrier.

```text
A new decision cycle begins only when all robots are either IDLE, DONE, or BLOCKED.
```

This is not the final decentralized design, but it is useful for demo stability.

Later, this can be changed to:

```text
neighbor-only barrier
```

or:

```text
task-dependency barrier
```

### 9.4 Known issue from previous attempt

A previous waiting mechanism was attempted where robots waited until action completion.

However, there were issues where the system effectively executed only at the single-robot level or became overly conservative.

This must be revisited.

The new synchronization layer should distinguish:

```text
waiting for the current decision cycle to finish
```

from:

```text
blocking the entire swarm unnecessarily
```

For the first demo, a conservative all-robot barrier is acceptable.

For later experiments, this should be refined into a local or dependency-based synchronization method.

---

## 10. Grid-size Agnostic BT

The identical BT must not contain hardcoded zone numbers.

Avoid:

```xml
<Reach zone="6"/>
<Place zone="11"/>
<ItemAt cube="C1" zone="16"/>
```

Use blackboard variables:

```xml
<Reach zone="{cube_current_zone}"/>
<Place zone="{closer_zone}"/>
<ItemAt cube="{target_cube}" zone="{closer_zone}"/>
```

The BT should not know whether the grid is 4x4, 5x5, 6x6, or 7x7.

Grid-dependent logic should be implemented in deterministic domain functions:

```text
get_neighbors(zone)
is_reachable(robot_id, zone)
find_closer_zone(cube_id, goal_zone)
is_zone_free(zone)
find_blocking_object(zone)
find_temp_zone(blocking_zone)
```

---

## 11. ReturnHome Policy

`ReturnHome` should not be included as a high-level BT node.

This policy is inherited from the previous free-form revision.

The high-level BT describes task logic:

```text
select contribution
allocate
satisfy preconditions
pick/place
```

Low-level motion handles physical reset behavior:

```text
move to pre-pick posture
pick
return to safe/home posture
move to pre-place posture
place
return to safe/home posture
```

Therefore:

```text
Do not add ReturnHome to the PPA-style BT XML.
```

---

## 12. Occupancy-aware Selection and ZoneFree

The previous free-form revision already identified the need to consider cube occupancy when selecting `closer_zone`.

This remains valid.

### 12.1 Selection-level avoidance

`SelectContributableCube` should avoid selecting a `closer_zone` that is already occupied when possible.

This is a preventive check.

### 12.2 PPA-level safety check

Even if selection-level avoidance is used, the PPA subtree should still check:

```text
ZoneFree(closer_zone)
```

This is the explicit PPA precondition.

Therefore, the final structure is:

```text
Selection layer:
  avoid occupied closer_zone if known and allowed

PPA ProblemSolvingBT:
  explicitly check ZoneFree before Place
```

---

## 13. Implementation Checklist

### 13.1 Simulator

Add dummy cube support.

Checklist:

```text
[ ] Add dummy cube spawn configuration.
[ ] Add dummy cubes to /sim_state.
[ ] Distinguish task_cube and dummy_cube.
[ ] Allow dummy cubes to be picked and placed.
[ ] Add zone occupancy query support.
[ ] Add test scenario where closer_zone is blocked by a dummy cube.
```

Example scenario:

```text
C1 starts at zone 1.
C1 goal requires moving through zone 6.
Dummy cube D1 starts at zone 6.
Robot selected for C1 must detect ZoneFree(6) failure.
```

---

### 13.2 BT Nodes

Add or update condition/action nodes.

Required:

```text
ItemAt
IsHolding
RobotAt
ZoneFree
BlockingObjectAt
ResolveBlockingObject
```

Optional for clearer structure:

```text
FindTemporaryZone
PickBlockingObject
PlaceBlockingObject
WaitForZoneFree
PublishHelpRequest
```

For A-1, `PublishHelpRequest` is not required yet.

For A-2, it becomes required.

---

### 13.3 Blackboard

Required blackboard fields:

```text
robot_id
target_cube
cube_current_zone
goal_zone
closer_zone
blocking_object
blocking_zone
temp_zone
cycle_id
execution_state
next_move
```

For A-2 future extension:

```text
help_request
parent_task
requester_robot_id
helper_robot_id
```

---

### 13.4 BT Generator

Update `bt_generator.py` so that instance BTs are generated in PPA-style form.

Important:

```text
Do not directly provide the final identical BT to the LLM.
Provide instance-level PPA-style BT examples only.
```

The generated instance BT should include:

```text
Post-condition:
  ItemAt(cube, closer_zone)

Preconditions:
  IsHolding(cube)
  RobotAt(cube_current_zone)
  RobotAt(closer_zone)
  ZoneFree(closer_zone)

Actions:
  Reach
  Pick
  Place
  ResolveBlockingObject
```

---

### 13.5 BT Synthesizer

Update `bt_synthesizer.py` to infer the common structure from multiple PPA-style instance BTs.

The synthesizer should generalize:

```text
specific cube id     → {target_cube}
specific source zone → {cube_current_zone}
specific closer zone → {closer_zone}
specific robot id    → {robot_id}
```

The synthesizer should not be given the final identical BT structure directly.

---

### 13.6 Synchronization

Update or revisit swarm synchronization.

Required:

```text
[ ] Add or reuse cycle_id.
[ ] Add execution_state.
[ ] Add RESOLVING_BLOCKER state.
[ ] Prevent new allocation cycle during blocker resolution.
[ ] Compare only same-cycle next_move messages.
[ ] Add conservative all-robot barrier for first demo.
[ ] Later replace with neighbor-only or dependency-based barrier.
```

---

## 14. Validation Scenarios

### Scenario 1 — Normal 1-hop move

```text
C1: zone 1 → zone 2
zone 2 is free
```

Expected:

```text
PPA post-condition fails.
Robot satisfies normal preconditions.
Robot moves C1 to zone 2.
```

---

### Scenario 2 — Normal relay

```text
C1: zone 1 → zone 6 → zone 11
all closer zones are free
```

Expected:

```text
Existing free-form contribution/allocation still works.
PPA-style subtree executes normal pick/place.
```

---

### Scenario 3 — Blocked closer zone, A-1

```text
C1: zone 1 → zone 6
D1 dummy cube at zone 6
```

Expected:

```text
Robot is allocated to move C1.
ZoneFree(6) fails.
Robot resolves blocker by moving D1 to temp zone.
Robot retries C1 → 6.
```

---

### Scenario 4 — Blocked closer zone, A-2 future

```text
C1: zone 1 → zone 6
D1 dummy cube at zone 6
Robot 4 is allocated for C1.
Robot 2 can clear D1.
```

Expected future behavior:

```text
Robot 4 publishes CLEAR_ZONE help request.
Robot 2 contributes to the help request.
Allocation selects Robot 2 as helper.
Robot 2 clears D1.
Robot 4 completes C1 → 6.
```

This scenario is not required for the first implementation.

---

### Scenario 5 — Goal already satisfied

```text
C1 is already at its goal zone.
```

Expected:

```text
AllGoalsSatisfied or ItemAt condition succeeds.
No unnecessary action is executed.
```

---

### Scenario 6 — No temporary zone available

```text
C1 needs zone 6.
D1 blocks zone 6.
No valid temp zone exists.
```

Expected first-version behavior:

```text
ResolveBlockingObject returns FAILURE.
Robot does not perform unsafe placement.
```

Future behavior may allow temporary holding or helper-based rearrangement.

---

### Scenario 7 — Dynamic grid smoke test

Run the same PPA-style BT on:

```text
4x4
5x5
6x6
7x7
```

Expected:

```text
The BT XML does not change.
Only domain functions and grid configuration change.
```

---

## 15. Research Explanation

This revision reframes the existing relay-style free-form BT as a PPA-style problem-solving tree.

The key idea is:

```text
The robot is not simply executing a fixed sequence.
It is trying to satisfy a post-condition.
If the post-condition fails, it checks the required preconditions.
If a precondition fails, a recovery or resolution branch can be activated.
```

For the first implementation, the allocated robot resolves blocked-zone preconditions locally.

For future work, contribution can be generalized:

```text
A robot can contribute either by moving the target cube
or by satisfying a failed precondition needed by another robot.
```

This creates a natural path from:

```text
free-form relay execution
```

to:

```text
PPA-style multi-robot precondition satisfaction
```

without immediately rewriting the full allocation framework.

---

## 16. Recommended Development Order

### Step 1 — Build PPA-style instance BT without dummy cube

```text
Convert existing free-form reach-pick-place instance BT into Post/Pre/Action form.
```

### Step 2 — Add dummy cube to simulator

```text
Spawn a dummy cube in a known closer_zone.
Publish it in /sim_state.
Allow it to be detected by ZoneFree.
```

### Step 3 — Implement ZoneFree

```text
ZoneFree(closer_zone) checks whether the closer zone is occupied.
```

### Step 4 — Implement A-1 ResolveBlockingObject

```text
Allocated robot clears the blocking cube itself.
```

### Step 5 — Add execution_state for blocker resolution

```text
RESOLVING_BLOCKER state prevents other robots from starting a new cycle too early.
```

### Step 6 — Synthesize identical BT from PPA-style instance BTs

```text
Do not give the final identical BT to the LLM.
Provide multiple PPA-style instance BTs.
Ask the LLM to infer the common structure.
```

### Step 7 — Add A-2 help-request extension

```text
CLEAR_ZONE help request.
Helper contribution.
Helper allocation.
Requester waits.
```

This is not required for the first implementation.

---

## 17. Commit Message Candidate

```text
plan: define PPA-style identical BT revision
```

Detailed body:

```text
- Define PPA-style ProblemSolvingBT structure
- Clarify cautious role of A* as instance/demo generator
- Preserve Contribution/Allocation as the base coordination layer
- Add design split between Allocation-first and PPA-before-allocation
- Choose Allocation-first with local blocker self-resolution as initial target
- Document future help-request based precondition contribution
- Add dummy cube simulation requirements
- Add synchronization requirements for variable-duration blocker resolution
- Preserve dynamic-grid and no-ReturnHome policies from Plan1_free
```

---

## 18. Open Questions

The following questions remain open:

```text
1. Should A* remain as an instance generator only, or should it be removed later?
2. How many PPA-style instance BTs are needed for reliable identical BT synthesis?
3. Should ZoneFree access full occupancy information or only condition-level exposed information?
4. How should temp zones be selected for blocking objects?
5. When should help-request based contribution be introduced?
6. How can synchronization avoid becoming too conservative?
7. How should non-dummy cubes be handled if they block another cube's path?
8. Should all cubes have equal priority in the first version?
```

For the current revision, these are not blockers.

The immediate target is:

```text
PPA-style instance BT
+ dummy cube in simulator
+ ZoneFree condition
+ local ResolveBlockingObject
+ synchronization for longer action duration
+ identical BT synthesis from examples
```
