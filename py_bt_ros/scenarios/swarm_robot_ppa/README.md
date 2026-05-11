# swarm_robot_ppa

PPA runtime scenario for `py_bt_ros`.

This scenario is the runtime bridge for the generated PPA pipeline output:

```text
ppa-swarm-robot-bt/PPA_IdenticalBT.xml
    -> py_bt_ros/scenarios/swarm_robot_ppa/default_bt.xml
    -> PPASwarmBTRunner full-tree tick
    -> /sim_state, /ppa/help_request, /bt/pick, /bt/place
```

## Why this runner is separate from free-form

The free-form runner flattens the BT and runs phases such as Select -> Allocation -> Execution. That is useful for synchronized action-sequence execution, but it can break PPA semantics such as:

```xml
<ReactiveFallback name="SatisfyZoneFree">
  <ZoneFree zone="{closer_zone}"/>
  <PublishHelpRequest robot="{robot_id}" zone="{closer_zone}"/>
</ReactiveFallback>
```

Therefore `modules/ppa_swarm_bt_runner.py` ticks the generated XML tree as a tree, preserving `ReactiveFallback` and `ReactiveSequence` behavior.

## Run

```bash
cd ~/swarm-robot-bt/py_bt_ros
source /opt/ros/humble/setup.bash
source ~/swarm-robot-bt/ros2_ws/install/setup.bash  # or your OMX sim workspace
python3 main_swarm.py --config scenarios/swarm_robot_ppa/configs/config_swarm_robot.yaml
```

## Important files

- `default_bt.xml`: copied from `ppa-swarm-robot-bt/PPA_IdenticalBT.xml`
- `bt_nodes.py`: free-form execution path plus PPA condition/help-request nodes
- `configs/config_swarm_robot.yaml`: selects `scenarios.swarm_robot_ppa` and `ppa_tree_tick` mode

## Current implementation status

Implemented for first Sim connection:

- `AllGoalsSatisfied`
- `UpdateSimState`
- `SelectContributableTask`
- `ItemAt`
- `ZoneFree`
- `PublishHelpRequest`
- `IsHolding`
- `RobotAt`
- existing `AllocationCheck`, `Reach`, `Pick`, `Place`

Still expected later:

- Sim-side dummy cube spawning/type support
- `/task_spec` -> target/dummy cube registration
- stronger runtime expansion from `PublishHelpRequest` into helper task allocation
- topic schema finalization for help request, proposals, allocation result, and task completion
