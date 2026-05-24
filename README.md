# Pygame BT ROS Grid Simulation

Behavior Tree XML을 입력으로 받아 3×3 grid 환경에서 박스를 옮기는 Pygame + ROS 2 시뮬레이션 프로젝트이다.  
BT executor가 주기적으로 XML을 tick하고, 각 action node는 ROS 2 Action Server로 goal을 보내며, Pygame 시뮬레이터는 해당 goal에 반응하여 로봇 팔과 박스 상태를 갱신한다.

---

## Overview


지원하는 핵심 동작은 아래와 같다.

- `Reach(robot_id, cell_id)`
- `Pick(robot_id)`
- `Place(robot_id)`
- `StateUpdate`
- `ItemAt`
- `IsHolding`
- `AllGoalsSatisfied`
- `IsCollided`

---

## Environment

- Ubuntu 22.04 , 24.04
- ROS 2 Humble / Jazzy
- Python 3.10
- pygame
- rclpy
- colcon

---

## Project Structure

```text
pybt_ros_grid_project/
├── LICENSE
├── config.yaml
├── config_robot_grid.yaml
├── docs/
│   ├── demo.gif
│   └── demo2.gif
├── grid_action_server.py
├── main.py
├── modules/
│   ├── agent.py
│   ├── base_bt_nodes.py
│   ├── base_bt_nodes_ros.py
│   ├── bt_constructor.py
│   ├── bt_runner.py
│   ├── bt_visualiser.py
│   ├── ppa_bt_constructor.py
│   ├── ros_bridge.py
│   └── utils.py
├── requirements.txt
├── ros2_ws/
│   ├── build/
│   ├── install/
│   ├── log/
│   └── src/
│       └── robot_grid_interfaces/
├── scenarios/
│   ├── example_turtlesim/
│   │   ├── bt_nodes.py
│   │   ├── default_bt.xml
│   │   ├── input_bt.xml
│   │   ├── ppa_library.csv
│   │   └── turtle_nav_action_server.py
│   └── robot_grid/
│       ├── __init__.py
│       ├── assets/
│       ├── bt_nodes.py
│       ├── default_bt.xml
│       ├── input_bt.xml
│       ├── ppa_library.csv
│       ├── results/
│       ├── sample.xml
│       └── world.py
```

---

## Grid Configuration

현재 시뮬레이터는 3×3 grid와 4개의 로봇 팔을 사용한다.

- Robot IDs: `R0`, `R1`, `R2`, `R3`
- Box IDs: `purple_box`, `orange_box`

cell ID는 아래 형식을 사용한다.

```text
0,0   0,1   0,2
1,0   1,1   1,2
2,0   2,1   2,2
```

예:
- `0,0` : 왼쪽 위
- `1,1` : 중앙
- `2,2` : 오른쪽 아래

---

## Features

- BT XML 기반 pick-and-place 실행
- ROS 2 Action Server 기반 Reach / Pick / Place
- Pygame 시뮬레이션 시각화
- `/box_states` 토픽으로 박스 상태 publish
- `/state_publisher` 토픽으로 전체 상태 publish

---

## Installation

### 1. git clone

```bash
cd ~
git clone https://github.com/jihoon0423/pygame_sim.git
cd pybt_ros_grid_project
```

### 2. install python packages

```bash
pip install -r requirements.txt
```

### 3. build ROS 2 interfaces

ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build
source install/setup.bash
cd ..
```

ROS 2 Jazzy
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build
source install/setup.bash
cd ..
```

---

## How to Run


### Terminal 1 — Pygame simulator + ROS Action Server

ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
cd ~/pybt_ros_grid_project/ros2_ws
source install/setup.bash
cd ..
python3 grid_action_server.py --config config_robot_grid.yaml
```

ROS 2 Jazzy
```bash
source /opt/ros/jazzy/setup.bash
cd ~/pybt_ros_grid_project/ros2_ws
source install/setup.bash
cd ..
python3 grid_action_server.py --config config_robot_grid.yaml
```
---

### Terminal 2 — BT executor

ROS 2 Humble
```bash
source /opt/ros/humble/setup.bash
cd ~/pybt_ros_grid_project/ros2_ws
source install/setup.bash
cd ..
python3 main_bt.py --config config_robot_grid.yaml
```

ROS 2 Jazzy
```bash
source /opt/ros/jazzy/setup.bash
cd ~/pybt_ros_grid_project/ros2_ws
source install/setup.bash
cd ..
python3 main_bt.py --config config_robot_grid.yaml
```


다른 XML 파일을 쓰고 싶으면 다음처럼 override할 수 있다.

```bash
python3 main_bt.py --config config.yaml --xml scenarios/robot_grid/default_bt.xml
```

tick 주기를 바꾸고 싶으면 다음처럼 실행한다.

```bash
python3 main_bt.py --config config.yaml --tick-period-sec 2.0
```

---

### Terminal 3 — ROS topic monitor

```bash
source /opt/ros/humble/setup.bash
cd ~/pybt_ros_grid_project/ros2_ws
source install/setup.bash

ros2 topic list
ros2 topic echo /box_states
ros2 topic echo /state_publisher
```

---

## Behavior Tree XML

입력 형식은 `BehaviorTree` XML이다.

### Example

```xml
<BehaviorTree>
  <Sequence>
    <StateUpdate />

    <Sequence>
      <Reach robot_id="R2" cell_id="2,0" />
      <Pick robot_id="R2" />
      <Reach robot_id="R2" cell_id="1,0" />
      <Place robot_id="R2" />
      <Reach robot_id="R0" cell_id="1,0" />
      <Pick robot_id="R0" />
      <Reach robot_id="R0" cell_id="1,1" />
      <Place robot_id="R0" />
      <Reach robot_id="R1" cell_id="1,1" />
      <Pick robot_id="R1" />
      <Reach robot_id="R1" cell_id="1,2" />
      <Place robot_id="R1" />
      <StateUpdate />
    </Sequence>

    <Sequence>
      <Reach robot_id="R1" cell_id="0,2" />
      <Pick robot_id="R1" />
      <Reach robot_id="R1" cell_id="1,1" />
      <Place robot_id="R1" />
      <Reach robot_id="R3" cell_id="1,1" />
      <Pick robot_id="R3" />
      <Reach robot_id="R3" cell_id="2,1" />
      <Place robot_id="R3" />
      <StateUpdate />
    </Sequence>

    <AllGoalsSatisfied />
  </Sequence>
</BehaviorTree>
```

---


### Action Nodes

#### Reach

지정한 로봇 팔을 특정 cell 방향으로 이동시킨다.

```xml
<Reach robot_id="R3" cell_id="2,0" />
```

Attributes:
- `robot_id`
- `cell_id`

---

#### Pick

로봇이 마지막으로 Reach한 위치의 박스를 집는다.

```xml
<Pick robot_id="R3" />
```

Attributes:
- `robot_id`

즉, 먼저 `Reach`로 위치를 정한 뒤 그 위치의 박스를 집는 방식이다.

---

#### Place

현재 들고 있는 박스를 마지막으로 Reach한 위치에 내려놓는다.

```xml
<Place robot_id="R3" />
```

Attributes:
- `robot_id`

---

### Condition Nodes

#### StateUpdate

현재 grid 상태를 blackboard에 갱신하고 ROS topic 상태와 동기화한다.

```xml
<StateUpdate />
```

---

#### ItemAt (부가적인 요소로 추가함)

특정 박스가 특정 cell에 있는지 확인한다.

```xml
<ItemAt item_id="purple_box" cell_id="1,2" />
```

---

#### IsHolding (부가적인 요소로 추가함)

특정 로봇이 무언가를 들고 있는지, 또는 특정 박스를 들고 있는지 확인한다.

```xml
<IsHolding robot_id="R3" />
```

또는

```xml
<IsHolding robot_id="R3" item_id="purple_box" />
```

---

#### AllGoalsSatisfied (부가적인 요소로 추가함)

모든 박스가 목표 위치에 도달했는지 확인한다.

```xml
<AllGoalsSatisfied />
```

---

#### IsCollided 

로봇 팔 충돌 여부를 확인한다.

```xml
<IsCollided />
```

또는 특정 로봇만 검사할 수도 있다.

```xml
<IsCollided robot_id="R3" />
```

---

## ROS 2 Interfaces

### Action Servers

- `/reach`
- `/pick`
- `/place`

### Topics

- `/state_publisher`
- `/box_states`

---

## State Topic Format

`/box_states`와 `/state_publisher`에는 JSON 문자열 형태의 상태가 publish된다.

예시:

```json
{
  "boxes": {
    "purple_box": {
      "cell": "1,2",
      "held_by": null,
      "goal_cell": "1,2"
    },
    "orange_box": {
      "cell": "2,1",
      "held_by": null,
      "goal_cell": "2,1"
    }
  },
  "robot_holding": {
    "R0": "empty",
    "R1": "empty",
    "R2": "empty",
    "R3": "empty"
  },
  "collisions": {
    "R0": false,
    "R1": false,
    "R2": false,
    "R3": false
  },
  "goals_satisfied": "2/2",
  "all_goals_satisfied": true,
  "status_message": "R1 -> place orange_box",
  "sim_time": 12.4
}
```

---

## How to Change Box Positions

박스 초기 위치와 목표 위치는 `sim/world.py` 상단의 `ITEM_STYLES`에서 수정한다.

현재 형식은 다음과 같다.

```python
ITEM_STYLES = {
    'purple_box': {
        'color': (167, 139, 179),
        'start': (2, 0),
        'goal': (1, 2),
        'label': 'PURPLE',
    },
    'orange_box': {
        'color': (178, 132, 88),
        'start': (0, 2),
        'goal': (2, 1),
        'label': 'ORANGE',
    },
}
```

### start 위치 변경

예를 들어 `purple_box`를 중앙에서 시작하게 하려면:

```python
'purple_box': {
    'color': (167, 139, 179),
    'start': (1, 1),
    'goal': (1, 2),
    'label': 'PURPLE',
}
```

### goal 위치 변경

예를 들어 `orange_box`의 목표를 오른쪽 아래로 바꾸려면:

```python
'orange_box': {
    'color': (178, 132, 88),
    'start': (0, 2),
    'goal': (2, 2),
    'label': 'ORANGE',
}
```

---

## How to Change Box Count

박스 개수를 줄이거나 늘리려면 `ITEM_STYLES`에 항목을 제거하거나 추가하면 된다.

### 박스를 1개만 사용할 경우

```python
ITEM_STYLES = {
    'purple_box': {
        'color': (167, 139, 179),
        'start': (2, 0),
        'goal': (1, 2),
        'label': 'PURPLE',
    },
}
```

이 경우 XML에서도 `orange_box` 관련 노드는 함께 제거해야 한다.

---

## Action

```bash
ros2 action send_goal /reach robot_grid_interfaces/action/Reach "{robot_id: 0, cell_id: '2,0'}"
```

위처럼 명령시 action이 유발되고 action 명령에 따라서 행동을 함

## Configuration

`config.yaml` 기본 설정:

```yaml
scenario:
  environment: scenarios.robot_grid
  ppa_library_path: "scenarios/robot_grid/ppa_library.csv"
  result_path: "scenarios/robot_grid/results"
  grid_size: 3 

agent:
  namespaces: ""
  behavior_tree_xml: "sample.xml"

bt_runner:
  bt_tick_rate: 10.0
  bt_visualiser:
    enabled: True
    screen_width: 600
    screen_height: 600
```
