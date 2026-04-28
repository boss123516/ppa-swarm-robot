# Swarm Robot Behavior Tree Workspace

본 레포지토리는 **다중 로봇 협업 작업 수행을 위한 Behavior Tree 기반 실행 프레임워크**를 구현하기 위한 워크스페이스입니다.

현재 프로젝트는 9대의 ROBOTIS OpenMANIPULATOR-X 형태의 로봇이 MuJoCo 시뮬레이션 환경에서 pick-and-place 작업을 수행하는 것을 목표로 합니다.

자연어 명령, LLM 기반 작업 해석, Behavior Tree 생성 및 실행, ROS 2 Action Server, MuJoCo 시뮬레이션을 하나의 구조로 연결하는 것이 핵심입니다.

---

## 1. 프로젝트 목표

이 프로젝트의 최종 목표는 단순히 로봇을 움직이는 것이 아니라, 다음 요소들을 하나의 시스템으로 통합하는 것입니다.

- 자연어 명령을 TaskSpec 형태로 변환
- LLM을 활용한 고수준 작업 계획 및 Behavior Tree 생성
- `py_bt_ros` 기반 Behavior Tree 실행
- ROS 2 Action Server를 통한 로봇 행동 호출
- MuJoCo 기반 9대 로봇 시뮬레이션
- 향후 MRTA, 분산 의사결정, 충돌 회피, 작업 재할당으로 확장

현재 단계에서는 **LLM + BT + ROS 2 + MuJoCo 시뮬레이션 연동 구조**를 구축하는 데 초점을 두고 있습니다.

---

## 2. 전체 실행 흐름

전체 시스템은 아래와 같은 흐름으로 동작합니다.

```text
사용자 자연어 명령
        ↓
NL Parser / LLM Planner
        ↓
TaskSpec JSON 생성
        ↓
Behavior Tree 생성 또는 선택
        ↓
py_bt_ros에서 BT 실행
        ↓
BT Action Server 호출
        ↓
Reach / Pick / Place Action 실행
        ↓
MuJoCo 시뮬레이션에서 로봇 동작
```

예시 TaskSpec은 다음과 같습니다.

```json
{
  "task_id": "task1",
  "source_zone": 3,
  "goal_zone": 7
}
```

---

## 3. 레포지토리 구조

```text
swarm-robot-bt/
├── omx_bt_planner/
│   ├── bt_motion_planner.py
│   └── test_integration.py
│
├── omx_multi_robot_sim/
│   └── robotis_omx/
│       ├── assets/
│       ├── generate_scene.py
│       ├── multi_robot_scene.xml
│       ├── omx.xml
│       └── sim_manager.py
│
├── py_bt_ros/
│   ├── main.py
│   ├── modules/
│   ├── scenarios/
│   └── ...
│
├── robotis_mujoco_menagerie/
│   ├── robotis_omx/
│   ├── robotis_open_manipulator_x/
│   ├── robotis_omy/
│   └── ...
│
├── ros2_ws/
│   └── src/
│       ├── omx_sim/
│       ├── omx_sim_interfaces/
│       └── omx_task_bridge/
│
├── swarm-robot-bt/
│   ├── main.py
│   ├── bt_generator.py
│   ├── bt_synthesizer.py
│   ├── bt_nodes.py
│   ├── bt_runner.py
│   ├── swarm_pipeline.py
│   ├── nl_parser.py
│   ├── astar_planner.py
│   └── ...
│
└── README.md
```

---

## 4. 주요 디렉토리 설명

### `omx_multi_robot_sim`

MuJoCo 기반 다중 로봇 시뮬레이션 환경입니다.

주요 역할은 다음과 같습니다.

- 9대 OMX 로봇 배치
- zone 기반 작업 공간 구성
- 물체 생성 및 goal zone 시각화
- `/sim_state` 상태 정보 발행
- MuJoCo 물리 시뮬레이션 관리

주요 파일:

```text
omx_multi_robot_sim/robotis_omx/sim_manager.py
omx_multi_robot_sim/robotis_omx/multi_robot_scene.xml
omx_multi_robot_sim/robotis_omx/generate_scene.py
```

---

### `ros2_ws`

ROS 2 통신을 담당하는 워크스페이스입니다.

포함된 주요 패키지는 다음과 같습니다.

#### `omx_sim`

시뮬레이션 실행용 ROS 2 노드가 들어 있습니다.

주요 파일:

```text
ros2_ws/src/omx_sim/omx_sim/sim_action_server.py
ros2_ws/src/omx_sim/omx_sim/bt_action_server.py
```

역할:

- `sim_action_server.py`
  - 실제 MuJoCo 시뮬레이션 제어
  - 저수준 Reach / Pick / Place 명령 처리

- `bt_action_server.py`
  - Behavior Tree에서 호출되는 BTPick / BTPlace / BTReach 처리
  - BT 노드와 simulation action server 사이의 중간 연결 계층

#### `omx_sim_interfaces`

ROS 2 custom action interface를 정의합니다.

주요 action:

```text
Reach.action
Pick.action
Place.action
MoveJoints.action
BTReach.action
BTPick.action
BTPlace.action
```

#### `omx_task_bridge`

자연어 또는 LLM 기반 작업 명령을 ROS 2 topic으로 변환하는 패키지입니다.

주요 파일:

```text
ros2_ws/src/omx_task_bridge/omx_task_bridge/nl_parser_node.py
ros2_ws/src/omx_task_bridge/omx_task_bridge/ollama_client.py
ros2_ws/src/omx_task_bridge/omx_task_bridge/task_schema.py
```

주요 topic:

```text
/task_spec
```

---

### `py_bt_ros`

Behavior Tree 실행 프레임워크입니다.

BT XML을 읽고, XML에 정의된 노드를 Python class와 연결하여 실행합니다.

주요 역할:

- Behavior Tree XML 로드
- BT tick 실행
- scenario-specific BT node 실행
- ROS 2 action client 호출

예상 실행 흐름:

```text
input_bt.xml
    ↓
bt_constructor.py
    ↓
scenario bt_nodes.py
    ↓
BTPick / BTPlace / BTReach
    ↓
ROS 2 Action Server
```

---

### `swarm-robot-bt`

LLM 기반 BT 생성, 작업 분배, 계획 검증, 안전성 검사 등을 담당하는 상위 planning 모듈입니다.

주요 파일:

```text
main.py
bt_generator.py
bt_synthesizer.py
bt_nodes.py
bt_runner.py
swarm_pipeline.py
astar_planner.py
safety_check.py
contribution_check.py
state_cache.py
nl_parser.py
```

주요 역할:

- TaskSpec 생성 및 파싱
- Global Plan 생성
- 로봇별 local BT 생성
- BT 실행 전 safety check
- 로봇 간 작업 기여도 및 계획 검증
- 향후 MRTA / CBBA / CBAA 기반 작업 할당으로 확장

---

### `robotis_mujoco_menagerie`

ROBOTIS 계열 로봇의 MuJoCo model asset을 포함합니다.

현재 프로젝트에서는 OMX 계열 로봇의 시각적/물리적 모델을 구성하는 데 사용됩니다.

---

## 5. 시스템 아키텍처

```text
+----------------------+
| 사용자 자연어 명령    |
+----------+-----------+
           |
           v
+----------------------+
| NL Parser / LLM      |
| TaskSpec 생성        |
+----------+-----------+
           |
           v
+----------------------+
| /task_spec Topic     |
| JSON Task Message    |
+----------+-----------+
           |
           v
+----------------------+
| BT Generator /       |
| BT Synthesizer       |
+----------+-----------+
           |
           v
+----------------------+
| py_bt_ros Runtime    |
| Behavior Tree Tick   |
+----------+-----------+
           |
           v
+----------------------+
| BT Action Server     |
| BTPick / BTPlace /   |
| BTReach              |
+----------+-----------+
           |
           v
+----------------------+
| Motion Planner       |
| Zone → Joint Sequence|
+----------+-----------+
           |
           v
+----------------------+
| Sim Action Server    |
| MuJoCo Control       |
+----------+-----------+
           |
           v
+----------------------+
| Multi-Robot Sim      |
+----------------------+
```

---

## 6. 개발 환경

현재 개발 및 테스트 환경은 다음을 기준으로 합니다.

```text
Ubuntu 22.04
ROS 2 Humble
Python 3.10
MuJoCo
py_trees
rclpy
pygame
```

Python dependency는 각 모듈의 `requirements.txt`를 기준으로 설치합니다.

```bash
cd ~/swarm-robot-bt/swarm-robot-bt
pip install -r requirements.txt
```

ROS 2 workspace는 다음과 같이 빌드합니다.

```bash
cd ~/swarm-robot-bt/ros2_ws
colcon build
source install/setup.bash
```

---

## 7. 실행 방법

전체 시스템은 보통 여러 개의 터미널에서 실행합니다.

### Terminal 1. Simulation Action Server 실행

```bash
cd ~/swarm-robot-bt/ros2_ws
source install/setup.bash
ros2 run omx_sim sim_action_server
```

### Terminal 2. BT Action Server 실행

```bash
cd ~/swarm-robot-bt/ros2_ws
source install/setup.bash
ros2 run omx_sim bt_action_server
```

### Terminal 3. Task Bridge 실행

```bash
cd ~/swarm-robot-bt/ros2_ws
source install/setup.bash
ros2 run omx_task_bridge nl_parser_node
```

### Terminal 4. Behavior Tree Runtime 실행

```bash
cd ~/swarm-robot-bt/py_bt_ros
python3 main.py
```

### Optional. LLM / BT Planning Pipeline 실행

```bash
cd ~/swarm-robot-bt/swarm-robot-bt
python3 main.py
```

---

## 8. 주요 ROS 2 Topic

```text
/sim_state
/task_spec
```

### `/sim_state`

MuJoCo 시뮬레이션 상태를 JSON 형태로 publish합니다.

예시 정보:

```text
robot_states
zone_objects
object_states
```

### `/task_spec`

자연어 명령 또는 LLM parser를 통해 생성된 작업 명세를 publish합니다.

예시:

```json
{
  "task_id": "task1",
  "source_zone": 3,
  "goal_zone": 7
}
```

---

## 9. Behavior Tree 실행 구조

현재 BT 실행 구조는 다음과 같은 형태를 기준으로 합니다.

```text
UpdateSimState
    ↓
HasTask
    ↓
Reach source zone
    ↓
Pick object
    ↓
Reach goal zone
    ↓
Place object
    ↓
Return home or finish
```

BT node와 ROS 2 action의 연결 관계는 다음과 같습니다.

```text
BTPick
    ↓
bt_action_server
    ↓
Pick / MoveJoints
    ↓
sim_action_server
    ↓
MuJoCo

BTPlace
    ↓
bt_action_server
    ↓
Place / MoveJoints
    ↓
sim_action_server
    ↓
MuJoCo

BTReach
    ↓
bt_action_server
    ↓
Reach / MoveJoints
    ↓
sim_action_server
    ↓
MuJoCo
```

---

## 10. 현재 구현 상태

현재 구현된 주요 기능은 다음과 같습니다.

- 9대 OMX 로봇 MuJoCo scene 구성
- zone 기반 작업 공간 구성
- ROS 2 custom action interface 정의
- simulation action server 구성
- BT action server 구성
- `/sim_state` 기반 상태 publish
- `/task_spec` 기반 작업 입력 구조
- `py_bt_ros` 기반 BT 실행 구조 연결
- LLM 기반 BT 생성 모듈 초안
- robot-specific local BT 생성 구조 초안
- safety check / contribution check 모듈 초안

---

## 11. 향후 개발 방향

향후 개발 방향은 다음과 같습니다.

- 로봇별 namespace 완전 분리
- 9대 로봇 동시 BT 실행 안정화
- pick-place-home 동작 간 충돌 방지
- 작업 완료 후 대기 / reservation 로직 추가
- MRTA 기반 task allocation 적용
- CBAA / CBBA 기반 분산 작업 할당 구조 실험
- LLM-generated BT와 hand-written BT 성능 비교
- centralized baseline과 decentralized BT 구조 비교
- makespan, completion rate, motion cost, communication cost 측정
- failure injection 및 recovery 실험

---

## 12. Git 관리 시 주의사항

다음 파일들은 GitHub에 올리지 않습니다.

```text
.env
*.key
__pycache__/
.venv/
build/
install/
log/
*.bag
*.db3
*.mp4
*.avi
*.zip
```

특히 `.env`에는 API key가 포함될 수 있으므로 절대 commit하지 않습니다.

예시 `.env`:

```bash
ANTHROPIC_API_KEY=your_api_key_here
```

GitHub에는 실제 API key를 올리지 않고, 필요한 경우 `.env.example`만 따로 제공합니다.

---

## 13. 참고 실행 순서 요약

```bash
# 1. ROS 2 workspace build
cd ~/swarm-robot-bt/ros2_ws
colcon build
source install/setup.bash

# 2. Simulation action server
ros2 run omx_sim sim_action_server

# 3. BT action server
ros2 run omx_sim bt_action_server

# 4. Task bridge
ros2 run omx_task_bridge nl_parser_node

# 5. py_bt_ros 실행
cd ~/swarm-robot-bt/py_bt_ros
python3 main.py
```

---

## 14. 프로젝트 방향성

본 프로젝트는 단순한 pick-and-place simulation이 아니라, **LLM 기반 계획 생성**, **Behavior Tree 기반 실행 제어**, **ROS 2 기반 로봇 통신**, **MuJoCo 기반 다중 로봇 시뮬레이션**을 연결하여 다중 로봇 협업 문제를 연구하기 위한 기반 시스템을 만드는 것을 목표로 합니다.

최종적으로는 중앙집중형 계획 방식과 분산형 Behavior Tree 실행 방식을 비교하고, LLM이 multi-robot task planning과 execution policy generation에 어떤 방식으로 기여할 수 있는지를 실험적으로 분석하는 것을 목표로 합니다.
