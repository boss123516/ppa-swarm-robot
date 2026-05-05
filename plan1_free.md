# Plan 1 — ICROS Revision: Identical BT, ReturnHome Refactor, Dynamic Grid

## Date

2026-05-03 

## Goal

This revision cleans up the current LLM-assisted Behavior Tree pipeline for the ICROS version of the project.

The main goal is to make the system structure clearer:

1. The LLM should not look like it is directly generating robot-specific action sequences.
2. The generated Behavior Tree should be an identical BT shared by all robots.
3. ReturnHome should not be treated as a high-level BT node.
4. The current 4x4 hardcoded grid assumptions should be refactored so that the system can be expanded to 5x5, 6x6, and 7x7 grids.

---

## 1. Refactor `bt_generator.py`

### Current Issue

`swarm-robot-bt/bt_generator.py` currently appears to generate instance-specific BTs by asking the LLM to connect robot action sequences.

This can make the LLM look like the actual task planner.

### Target Direction

Change `bt_generator.py` so that the LLM is only responsible for generating or validating a fixed identical BT skeleton.

The LLM should not:

- assign tasks to robots
- decide robot-specific action sequences
- hardcode robot IDs
- hardcode zone numbers
- hardcode a 4x4 grid
- generate ReturnHome nodes

### Expected Identical BT Structure

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="IdenticalBT">
    <Sequence>
      <ContributionCheck/>
      <FindContributableCube/>
      <AllocationCheck/>
      <Reach zone="{cube_current_zone}"/>
      <Pick cube="{target_cube}"/>
      <Reach zone="{closer_zone}"/>
      <Place zone="{closer_zone}"/>
    </Sequence>
  </BehaviorTree>
</root>
```

### Design Meaning

All robots execute the same BT.

Each robot uses its own local blackboard variables:

- `target_cube`
- `cube_current_zone`
- `closer_zone`
- `next_move`
- `robot_id`

The actual decision logic is handled by deterministic BT nodes such as:

- `ContributionCheck`
- `FindContributableCube`
- `AllocationCheck`

The LLM is only used as a BT skeleton composer under a fixed node contract.

---

## 2. Refactor `bt_synthesizer.py`

### Current Issue

`bt_synthesizer.py` still contains 4x4 grid assumptions and ReturnHome-related prompt text.

Examples of current assumptions:

- 4x4 grid
- zones 1 to 16
- 9 robot arms
- ReturnHome after Place

### Target Direction

Update the prompts and fallback logic so that:

- grid size is configurable
- zone count is not fixed
- robot count is not fixed
- ReturnHome is not included in the high-level BT
- the output is a shared identical BT

### Required Change

Remove or replace prompt phrases such as:

```text
9 robot arms are fixed on a 4x4 grid
zones 1~16
ReturnHome()
ReturnHome MUST run after Place
return home
```

Replace with:

```text
Multiple robot arms are fixed around a configurable d x d grid.
The BT must not assume a specific grid size.
Do not include ReturnHome in the BT XML.
Returning to home is handled inside the low-level motion sequence.
```

---

## 3. Remove ReturnHome from High-Level BT

### Current Issue

ReturnHome was added to solve a low-level 3D simulation collision issue.

However, ReturnHome is not really a high-level behavior decision.
It is closer to a motion-level recovery or reset waypoint.

### Target Direction

Remove ReturnHome from the high-level BT XML.

Instead, keep the home-return movement inside the low-level motion planner.

### Correct Layer

ReturnHome should be handled in:

```text
omx_bt_planner/bt_motion_planner.py
```

or inside the action execution sequence called by:

```text
omx_bt_planner/bt_action_server.py
```

### Reason

The high-level BT should describe task logic:

```text
check contribution
select cube
check allocation
reach
pick
reach
place
```

The low-level motion planner should handle physical execution details:

```text
move to pre-pick posture
pick
move to safe/home posture
move to pre-place posture
place
move to safe/home posture
```

---

## 4. Refactor Grid Configuration

### Current Issue

Several files assume a fixed 4x4 grid.

Known examples:

```text
GRID_SIZE = 4
TOTAL_ZONES = 16
TOTAL_ROBOTS = 9
zone 1 ~ zone 16
3x3 robot placement
```

### Target Direction

Use a dynamic grid size parameter.

For a grid size `d`:

```text
number of zones  = d x d
number of robots = (d - 1) x (d - 1)
```

Examples:

| Grid | Zones | Robots |
|---|---:|---:|
| 4x4 | 16 | 9 |
| 5x5 | 25 | 16 |
| 6x6 | 36 | 25 |
| 7x7 | 49 | 36 |

### Target Config

Add or update:

```python
GRID_SIZE = int(os.getenv("OMX_GRID_SIZE", "4"))

TOTAL_ZONES = GRID_SIZE * GRID_SIZE
TOTAL_ROBOTS = (GRID_SIZE - 1) * (GRID_SIZE - 1)
```

Also generate adjacency dynamically:

```python
def build_adjacent_zones(grid_size):
    ...
```

---

## 5. Refactor `bt_motion_planner.py`

### Current Issue

The zone center and robot base position calculations assume:

- 4x4 zones
- 3x3 robots
- fixed coordinate layout

### Target Direction

Make the following functions depend on `GRID_SIZE`:

```python
_zone_center(zone_id)
_robot_position(robot_id)
_calculate_j1(robot_id, zone_id)
```

### Expected Behavior

When `OMX_GRID_SIZE=5`:

- zone count becomes 25
- robot count becomes 16
- robot base positions are calculated as a 4x4 robot layout
- zone centers are calculated as a 5x5 zone layout

---

## 6. Refactor Scene Generation

### Current Issue

`generate_scene.py` currently assumes:

```python
GRID_COLS = 4
GRID_ROWS = 4
NUM_ROBOTS = 9
```

### Target Direction

Change scene generation so that `multi_robot_scene.xml` can be generated for:

- 4x4
- 5x5
- 6x6
- 7x7

### Required Logic

```python
GRID_SIZE = int(os.getenv("OMX_GRID_SIZE", "4"))
GRID_COLS = GRID_SIZE
GRID_ROWS = GRID_SIZE
NUM_ROBOTS = (GRID_SIZE - 1) * (GRID_SIZE - 1)
```

---

## 7. Validation Checklist

### BT Generator

Run:

```bash
cd ~/swarm-robot-bt/swarm-robot-bt
python3 bt_generator.py
cat IdenticalBT.xml
```

Check:

- no ReturnHome
- no hardcoded zone number
- no robot-specific BT
- one shared IdenticalBT

---

### Config Test

Run:

```bash
cd ~/swarm-robot-bt/swarm-robot-bt

python3 - <<'PY'
from config import GRID_SIZE, TOTAL_ZONES, TOTAL_ROBOTS, ADJACENT_ZONES

print("GRID_SIZE:", GRID_SIZE)
print("TOTAL_ZONES:", TOTAL_ZONES)
print("TOTAL_ROBOTS:", TOTAL_ROBOTS)
print("R1:", ADJACENT_ZONES[1])
print("Last robot:", ADJACENT_ZONES[TOTAL_ROBOTS])
PY
```

Expected for default 4x4:

```text
GRID_SIZE: 4
TOTAL_ZONES: 16
TOTAL_ROBOTS: 9
R1: [1, 2, 5, 6]
Last robot: [11, 12, 15, 16]
```

Run 5x5 test:

```bash
OMX_GRID_SIZE=5 python3 - <<'PY'
from config import GRID_SIZE, TOTAL_ZONES, TOTAL_ROBOTS, ADJACENT_ZONES

print("GRID_SIZE:", GRID_SIZE)
print("TOTAL_ZONES:", TOTAL_ZONES)
print("TOTAL_ROBOTS:", TOTAL_ROBOTS)
print("R1:", ADJACENT_ZONES[1])
print("Last robot:", ADJACENT_ZONES[TOTAL_ROBOTS])
PY
```

Expected:

```text
GRID_SIZE: 5
TOTAL_ZONES: 25
TOTAL_ROBOTS: 16
R1: [1, 2, 6, 7]
Last robot: [19, 20, 24, 25]
```

---

## 8. Commit Message Candidate

```text
refactor: constrain LLM BT generation and support dynamic grid size
```

Detailed commit body:

```text
- Restrict LLM role to identical BT skeleton generation
- Remove ReturnHome from high-level BT XML
- Move home-return behavior to low-level motion sequence
- Replace 4x4 hardcoded grid assumptions with configurable GRID_SIZE
- Prepare planner and scene generation for 5x5 to 7x7 expansion
```

---

## 9. Research Explanation

This revision clarifies the role separation between LLM, BT, allocation, and low-level motion execution.

The LLM is not used as a robot-specific task planner.
Instead, it generates a shared identical Behavior Tree under a fixed node contract.

Task selection and allocation are handled by deterministic BT nodes.
Motion-level safety behavior such as returning to a home posture is handled by the low-level motion planner.

This makes the architecture more suitable for ICROS-style explanation and future experiments on scalable decentralized multi-robot coordination.



## 10. Additional Revision: Merge Contribution Nodes

### Background

Professor suggested that `ContributionCheck` and `FindContributableCube` may be merged because both nodes are related to the same local decision process.

The original structure was:

```xml
<Sequence>
  <ContributionCheck/>
  <FindContributableCube/>
  <AllocationCheck/>
  <Reach zone="{cube_current_zone}"/>
  <Pick cube="{target_cube}"/>
  <Reach zone="{closer_zone}"/>
  <Place zone="{closer_zone}"/>
</Sequence>



Step 1. Task decomposition
NL command is parsed into a TaskSpec.

Step 2. Instance-level planning
A deterministic planner generates a GlobalPlan and robot-specific local plans.

Step 3. Instance BT generation
The LLM converts each robot-specific local plan into an instance-specific local BT.

Step 4. Problem-solving abstraction
The LLM observes the generated instance-specific BTs and extracts a common manipulation subtree, called ProblemSolvingBT.

Step 5. Identical BT synthesis
The LLM combines the extracted ProblemSolvingBT with predefined decentralized decision nodes:
SelectContributableCube and AllocationCheck.

Step 6. Shared execution
All robots execute the same IdenticalBT with different local blackboards.

### low level control ->deterministic sim 
bt_motion_planner.py 

1. Home 기본 상태는 항상 gripper closed
2. Pick 직전 접근 단계에서만 gripper open
3. Pick 순간 gripper close
4. Pick 후 home 복귀도 gripper closed 유지
5. Place 접근은 gripper closed
6. Place 순간 gripper open
7. Place 후 home 복귀
8. Home에서 다시 gripper close
9. BT 레벨에는 ReturnHome 노드 추가하지 않음
10. Pick / Place 내부 low-level sequence가 home 복귀까지 포함
11. GRID_SIZE 기반으로 4x4, 5x5, 6x6, 7x7 확장 가능




## 11. Remaining Issue: Asynchronous BT Tick and Decision Cycle Misalignment

### Problem

During multi-robot execution, all 9 robots run the same IdenticalBT in parallel.

However, each robot's low-level pick/place sequence may take a different amount of time depending on:

- source zone
- target closer zone
- J1 rotation angle
- pick/place duration
- home return duration
- whether the robot is waiting due to allocation conflict

As a result, the BTs are ticked in parallel, but the actual decision cycles are not synchronized.

Example:

```text
Robot 1:
  move cube from zone 1 to zone 2
  finishes early

Robot 2:
  move cube from zone 4 to zone 7
  takes longer

Robot 1:
  starts next SelectContributableCube / AllocationCheck cycle

Robot 2:
  is still executing Pick/Place/Home sequence


## 11. Remaining Issue: Asynchronous BT Tick and Decision Cycle Misalignment

### Problem

현재 9개의 로봇은 모두 동일한 `IdenticalBT`를 병렬로 실행한다.

하지만 각 로봇이 수행하는 low-level `Pick` / `Place` sequence의 실제 실행 시간은 서로 다를 수 있다. 예를 들어, 어떤 로봇은 `zone 1 → zone 2`처럼 짧은 이동을 수행하고, 다른 로봇은 `zone 4 → zone 7`처럼 더 긴 회전 및 이동을 수행할 수 있다.

이 경우 모든 BT가 같은 tick rate로 실행되더라도, 실제 action completion timing은 서로 달라진다.

즉, 문제는 단순히 BT tick rate가 빠르다는 것이 아니라, 각 로봇이 서로 다른 시점에 다음 decision cycle로 진입한다는 점이다.

```text
Robot 1:
  Pick / Place / Home sequence를 먼저 완료
  → 다음 SelectContributableCube / AllocationCheck cycle로 진입

Robot 2:
  아직 Pick / Place / Home sequence 수행 중

Robot 3:
  Robot 1의 새로운 next_move와 Robot 2의 stale state를 동시에 보게 됨
```

이렇게 되면 `/robot_i/next_move`를 기반으로 한 allocation 비교가 같은 cycle의 후보들끼리 이루어지지 않고, 이전 cycle과 다음 cycle의 정보가 섞이는 문제가 발생한다.

---

### Why This Causes Collision or Allocation Errors

현재 `IdenticalBT` 구조는 다음과 같다.

```xml
<Sequence>
  <SelectContributableCube/>
  <AllocationCheck/>
  <Reach zone="{cube_current_zone}"/>
  <Pick cube="{target_cube}"/>
  <Reach zone="{closer_zone}"/>
  <Place zone="{closer_zone}"/>
</Sequence>
```

각 로봇은 `SelectContributableCube`에서 자신이 옮길 수 있는 후보 move를 선택하고, 이를 `/robot_i/next_move` topic으로 publish한다. 이후 `AllocationCheck`에서 다른 로봇들의 `next_move`를 비교하여 충돌 가능성을 판단한다.

문제는 어떤 로봇은 이미 이전 action을 끝내고 새로운 `next_move`를 publish하는 반면, 다른 로봇은 아직 이전 action의 home 복귀 중일 수 있다는 점이다.

이 경우 다음과 같은 상황이 발생할 수 있다.

```text
Robot A: 이전 move를 끝내고 next_move를 clear함
Robot B: 아직 home 복귀 중
Robot C: 새로운 allocation round 시작
Robot D: stale next_move 또는 missing next_move를 기준으로 판단
```

결과적으로 `AllocationCheck`가 실제 물리적 실행 상태와 어긋난 정보를 기준으로 판단하게 되고, 두 로봇이 같은 `closer_zone` 또는 인접 충돌 영역으로 들어가는 문제가 생길 수 있다.

---

### Core Diagnosis

핵심 원인은 다음과 같다.

```text
BT tick synchronization ≠ decision-cycle synchronization
```

BT tick은 주기적으로 실행되고 있지만, 각 로봇의 low-level action completion timing은 서로 다르다. 따라서 단순히 tick rate를 낮추는 것만으로는 문제를 완전히 해결하기 어렵다.

필요한 것은 각 로봇이 같은 decision cycle 안에서 후보를 제안하고, 같은 cycle의 후보끼리 allocation을 수행하며, 해당 cycle의 execution이 끝난 뒤에야 다음 cycle로 넘어가는 구조이다.

---

### Target Direction

가벼운 cycle-level synchronization layer를 추가한다.

목표는 centralized planner를 만드는 것이 아니라, decentralized BT 실행 과정에서 decision phase를 맞추는 것이다.

전체 흐름은 다음과 같이 나눌 수 있다.

```text
Phase 1: local contribution selection
Phase 2: next_move announcement
Phase 3: allocation conflict resolution
Phase 4: execution
Phase 5: completion announcement
Phase 6: next decision cycle
```

각 로봇은 현재 cycle이 완료되기 전까지 다음 `SelectContributableCube` / `AllocationCheck` cycle로 넘어가지 않아야 한다.

---

### Proposed Solution A: Add `cycle_id` to `next_move`

현재 `next_move` message는 대략 다음과 같다.

```json
{
  "valid": true,
  "robot_id": 1,
  "target_cube": "C1",
  "current_zone": 1,
  "closer_zone": 2,
  "cost": 0
}
```

여기에 `cycle_id`를 추가한다.

```json
{
  "valid": true,
  "cycle_id": 3,
  "robot_id": 1,
  "target_cube": "C1",
  "current_zone": 1,
  "closer_zone": 2,
  "status": "PROPOSED",
  "cost": 0
}
```

이후 `AllocationCheck`는 같은 `cycle_id`를 가진 `next_move`만 비교한다.

```text
neighbor_move["cycle_id"] == my_cycle_id
```

이렇게 하면 이전 cycle의 stale message와 다음 cycle의 새로운 proposal이 섞이는 문제를 줄일 수 있다.

---

### Proposed Solution B: Add Execution State Topic

각 로봇은 자신의 execution state를 별도 topic으로 publish한다.

```text
/robot_i/execution_state
```

예시 message는 다음과 같다.

```json
{
  "robot_id": 1,
  "cycle_id": 3,
  "state": "EXECUTING"
}
```

가능한 state는 다음과 같이 둔다.

```text
IDLE
PROPOSED
ALLOCATED
EXECUTING
DONE
BLOCKED
```

각 state의 의미는 다음과 같다.

```text
IDLE:
  현재 cycle에서 아직 후보 move 없음

PROPOSED:
  SelectContributableCube에서 next_move 후보를 publish한 상태

ALLOCATED:
  AllocationCheck에서 winner로 선정된 상태

EXECUTING:
  Pick / Place / Home sequence 수행 중

DONE:
  현재 cycle의 execution 완료

BLOCKED:
  AllocationCheck에서 loser가 되어 winner 완료를 기다리는 상태
```

---

### Proposed Solution C: Barrier Before Next Allocation

새로운 cycle을 시작하기 전에, 로봇은 관련 로봇들이 아직 실행 중인지 확인한다.

초기 구현에서는 모든 로봇을 synchronization group으로 둔다.

```text
All-robot barrier
```

즉, 어떤 로봇이라도 다음 상태에 있으면 새로운 cycle로 넘어가지 않는다.

```text
PROPOSED
ALLOCATED
EXECUTING
```

다음 상태일 때만 새로운 cycle을 시작할 수 있다.

```text
IDLE
DONE
BLOCKED
```

향후 decentralized setting을 더 강조하려면 all-robot barrier를 neighbor-only barrier로 줄일 수 있다.

```text
Future version:
  Neighbor-only barrier
```

---

### Proposed Solution D: Allocation Window

현재 `AllocationCheck`에는 `allocation_announce_count`를 이용해 몇 tick 동안 기다리는 로직이 있다.

하지만 이 대기는 local counter에 가깝고, shared decision cycle과 직접 연결되어 있지 않다.

이를 다음과 같이 개선한다.

```text
allocation_announce_count
+ cycle_id
+ execution_state
```

즉, 로봇은 `next_move`를 publish한 뒤 일정 tick 동안 같은 `cycle_id`의 proposal을 모은다. 이후 `AllocationCheck`는 같은 cycle 안에서 제안된 후보 move만 비교한다.

---

### Recommended Implementation Plan

#### Step 1: Add `cycle_id` to local blackboard

각 로봇은 local blackboard에 `cycle_id`를 유지한다.

```text
blackboard["cycle_id"]
```

초기값은 `0`으로 둔다.

`cycle_id`는 현재 execution cycle이 완전히 끝난 뒤 증가시킨다.

---

#### Step 2: Include `cycle_id` in `next_move`

`publish_next_move()`에서 다음 정보를 포함한다.

```json
{
  "valid": true,
  "cycle_id": 3,
  "robot_id": 1,
  "target_cube": "C1",
  "current_zone": 1,
  "closer_zone": 2,
  "status": "PROPOSED",
  "cost": 0
}
```

`clear_next_move()`에서도 같은 `cycle_id`를 포함하여 해당 cycle의 proposal이 invalid 되었음을 명확히 한다.

---

#### Step 3: Compare only same-cycle `next_move`

`AllocationCheck`는 자신의 `cycle_id`와 동일한 neighbor message만 비교한다.

```text
if neighbor_move["cycle_id"] != my_cycle_id:
    ignore
```

이렇게 하면 stale proposal 또는 future proposal이 현재 allocation에 섞이지 않는다.

---

#### Step 4: Add `/robot_i/execution_state`

각 로봇은 자신의 execution phase를 publish한다.

```text
/robot_i/execution_state
```

예시:

```json
{
  "robot_id": 1,
  "cycle_id": 3,
  "state": "EXECUTING"
}
```

`ensure_swarm_context()`에서 publisher와 subscriber를 추가하고, shared context에 다른 로봇들의 execution state를 저장한다.

---

#### Step 5: Update state transitions

추천 state transition은 다음과 같다.

```text
SelectContributableCube SUCCESS
  → PROPOSED

AllocationCheck winner
  → ALLOCATED

Pick / Place running
  → EXECUTING

Place SUCCESS and assignment clear
  → DONE

Next cycle begins
  → IDLE or PROPOSED
```

loser의 경우:

```text
AllocationCheck loser
  → BLOCKED
```

그리고 winner의 current cycle이 끝나면 loser는 다시 다음 cycle에서 후보를 찾는다.

---

#### Step 6: Add barrier before `SelectContributableCube`

`SelectContributableCube`가 새로운 후보를 찾기 전에, 관련 로봇들이 아직 실행 중인지 확인한다.

다음 상태가 하나라도 있으면 대기한다.

```text
PROPOSED
ALLOCATED
EXECUTING
```

대기 시:

```text
return RUNNING
```

초기 구현에서는 모든 로봇을 확인하고, 이후에는 neighbor-only 방식으로 줄인다.

---

### Initial Practical Version

현재 demo 안정화를 위해서는 먼저 간단한 all-robot synchronization을 적용한다.

```text
A robot starts a new cycle only when all robots are either IDLE, DONE, or BLOCKED.
```

이는 완전한 decentralized communication constraint 실험용 구조는 아니지만, 현재 충돌 문제를 안정화하는 디버깅 단계에서는 적절하다.

추후 논문 실험에서는 all-robot barrier를 neighbor-only barrier로 바꾸어 decentralized setting을 더 명확히 할 수 있다.

---

### Expected Effect

이 수정이 적용되면 다음 문제가 완화된다.

```text
some robots finish early
some robots are still returning home
early robots start the next allocation round
next_move messages become misaligned
robots collide
```

수정 후에는 다음 구조가 된다.

```text
all robots participate in the same decision cycle
allocation compares same-cycle next_move messages
early robots wait for slower robots
next allocation starts only after the current execution round is complete
```

---

### Research Interpretation

이 수정은 centralized planning을 추가하는 것이 아니라, shared BT 기반 decentralized execution에서 decision phase를 명시적으로 동기화하는 것이다.

최종 시스템은 다음과 같이 설명할 수 있다.

```text
IdenticalBT
+ local blackboard
+ next_move communication
+ cycle-level synchronization
```

이 구조는 동일한 BT를 모든 로봇이 공유하면서도, 실제 실행 단계에서 발생하는 asynchronous completion 문제를 완화한다.




## Cube Occupancy-Aware Next Zone Selection

현재 BT 기반 swarm 로직은 각 로봇이 `closer_zone`을 계산한 뒤, 다른 로봇의 `next_move`와 비교하여 충돌 여부를 판단한다. 하지만 이 방식은 주로 “이번 cycle에서 다른 로봇이 이동하려는 next cell”만 확인하므로, 이미 특정 zone에 놓여 있는 cube의 위치를 충분히 고려하지 못한다.

예를 들어 C1의 goal zone이 10이고 이미 zone 10에 cube가 존재하는 상황에서, 다른 로봇이 `closer_zone=10`을 선택할 경우, 현재 로직은 다른 로봇의 next cell과만 비교하기 때문에 해당 zone이 이미 점유되어 있다는 사실을 놓칠 수 있다. 이 경우 여러 cube가 같은 zone에 중복 배치되는 문제가 발생할 수 있다.

따라서 `SelectContributableCube` 또는 `find_contributable_cube()` 단계에서 `closer_zone` 후보를 계산할 때, 단순히 goal까지의 Manhattan distance가 줄어드는지만 보는 것이 아니라, 현재 `/sim_state`의 `cube_states`를 기반으로 해당 zone이 이미 다른 cube에 의해 점유되어 있는지도 함께 확인해야 한다.

수정 방향은 다음과 같다.

1. `/sim_state`의 `cube_states`를 이용해 현재 모든 cube의 위치를 추적한다.
2. `find_contributable_cube()`에서 candidate closer zone을 만들 때, 이미 다른 cube가 위치한 zone은 후보에서 제외한다.
3. 단, 현재 옮기려는 자기 cube의 current zone은 예외로 처리한다.
4. AllocationCheck에서는 기존처럼 다른 로봇의 next_move와 비교하되, selection 단계에서 이미 occupied zone을 피하도록 한다.
5. 결과적으로 충돌 판단 기준은 `next cell conflict`뿐 아니라 `current cube occupancy conflict`까지 포함해야 한다.

즉, 기존 판단이 다음과 같았다면:

- 다른 로봇이 같은 closer_zone으로 가는가?
- 다른 로봇이 같은 current_zone에서 pick하려 하는가?
- 같은 cube를 동시에 옮기려 하는가?

추가로 다음 조건이 들어가야 한다:

- 내가 선택한 closer_zone에 이미 다른 cube가 존재하는가?

이를 통해 각 로봇은 마지막으로 기록된 cube 위치를 고려하여, 이미 cube가 놓인 zone에 다른 cube를 중복 배치하지 않도록 한다.