# Review 1: Synchronized Swarm BT 구현 및 디버깅 정리

## 1. 오늘 작업의 큰 목적

오늘 작업의 핵심 목적은 기존 `py_bt_ros` 기반 swarm robot BT 실행 구조에서 발생하던 **동기화 문제**, **allocation 문제**, **cube 중복 배치 문제**를 정리하고, 이를 해결하기 위한 새로운 실행 구조를 설계하는 것이었다.

기존에는 9개의 로봇을 각각 독립적인 `py_bt_ros` 프로세스로 실행하였다.

```text
python3 main.py --ns /robot_1
python3 main.py --ns /robot_2
...
python3 main.py --ns /robot_9
```

겉으로는 9개의 로봇이 병렬적으로 BT를 실행하는 것처럼 보였지만, 실제로는 각 로봇이 서로 다른 프로세스에서 독립적으로 tick되고 있었다. 따라서 완전한 의미의 동기식 병렬 실행이 아니었다.

이로 인해 어떤 로봇은 먼저 `SelectContributableCube` 계산을 끝내고 `AllocationCheck`로 넘어가고, 다른 로봇은 아직 후보 계산도 끝나지 않은 상태가 발생했다.

결과적으로 allocation 결과가 알고리즘 자체보다 **프로세스 실행 순서**, **tick 타이밍**, **ROS callback 수신 타이밍**에 영향을 받는 문제가 확인되었다.

---

## 2. 기존 구조의 문제점

### 2.1 9개 독립 BT 프로세스의 한계

기존 구조는 로봇마다 하나의 BT 프로세스를 띄우는 방식이었다.

```text
R1 BT process
R2 BT process
R3 BT process
...
R9 BT process
```

각 프로세스는 같은 `default_bt.xml`을 읽지만, 실제 실행은 각각 독립적으로 이루어진다.

따라서 다음과 같은 문제가 발생했다.

```text
R3가 먼저 Select 계산 완료
→ R3가 먼저 AllocationCheck 진입
→ R3가 먼저 실행 후보가 됨
→ 다른 로봇들은 아직 후보 계산이 끝나지 않음
```

우리가 원하는 구조는 다음과 같았다.

```text
모든 로봇이 동시에 후보 계산
→ 모든 후보가 모인 뒤 allocation
→ winner들이 동시에 실행
```

하지만 실제 구조는 다음에 가까웠다.

```text
먼저 tick된 로봇이 먼저 계산
→ 먼저 allocation 진입
→ 먼저 실행
```

따라서 기존 방식은 진정한 의미의 synchronized multi-robot BT 실행 구조가 아니었다.

### 2.2 launch 파일만으로는 해결되지 않음

9개의 BT 프로세스를 launch 파일로 동시에 실행하는 것도 시도했다. 하지만 동시에 프로세스를 시작하는 것과, 각 로봇의 BT decision cycle이 같은 시점에 동기화되는 것은 다르다.

launch 파일은 9개의 프로세스를 거의 동시에 띄워줄 수는 있지만, 각 프로세스의 BT tick, ROS callback 처리, action server 응답 타이밍까지 맞춰주지는 못한다.

따라서 launch 파일은 터미널 9개를 여는 불편함은 줄여주지만, multi-robot decision synchronization 문제의 근본 해결책은 아니었다.

---

## 3. py_bt_ros 자체에 대한 판단

오늘 디버깅을 통해 확인한 중요한 판단은 다음과 같다.

```text
py_bt_ros는 단일 agent의 BT 실행에는 적합하지만,
여러 agent의 BT를 하나의 decision cycle로 동기화해서 실행하는 기능은 기본적으로 제공하지 않는다.
```

즉, `py_bt_ros`를 9개 프로세스로 실행한다고 해서 하나의 병렬 BT가 되는 것은 아니다.

정확히는 다음과 같다.

```text
9개의 독립 BT runner ≠ 1개의 synchronized swarm BT runner
```

따라서 기존처럼 터미널 9개를 열거나 launch 파일로 9개 프로세스를 동시에 실행하는 방식은 근본적인 해결책이 아니라고 판단했다.

---

## 4. 중간에 검토했던 해결책들

### 4.1 next_move 기반 executing lock 방식

처음에는 `/robot_i/next_move` 메시지에 `phase`를 추가하는 방식을 검토했다.

예시는 다음과 같다.

```json
{
  "valid": true,
  "robot_id": 8,
  "target_cube": "C2",
  "current_zone": 7,
  "closer_zone": 11,
  "phase": "executing"
}
```

의도는 다음과 같았다.

```text
어떤 로봇이 이미 cube를 실행 중이면,
다른 로봇이 그 cube를 다시 pick하지 못하게 막는다.
```

하지만 이 방식은 현재 프로젝트의 relay 구조와 맞지 않는다고 판단했다.

이 프로젝트에서는 하나의 cube를 여러 로봇이 순차적으로 relay할 수 있어야 한다. 그런데 `same_cube + executing lock`을 강하게 걸면, 다음 relay 로봇까지 불필요하게 막을 수 있다.

따라서 이 방식은 폐기하였다.

```text
결론: executing lock 방식은 사용하지 않음
```

---

## 5. cube 상태 기반 해결 방향

### 5.1 held_by / status 필요성

실행 중인 cube를 막기 위해서는 robot의 `next_move`를 lock처럼 쓰는 것보다, cube 자체의 상태를 `/sim_state`에 명확히 표현하는 것이 더 적절하다고 판단했다.

목표로 한 `/sim_state` 구조는 다음과 같다.

```json
"cube_states": {
  "C1": {
    "current": 6,
    "goal": 16,
    "held_by": 2,
    "status": "held"
  }
}
```

이렇게 하면 각 로봇은 cube가 현재 zone에 놓여 있는지, 아니면 어떤 로봇이 들고 있는지를 구분할 수 있다.

필요한 상태는 다음과 같다.

```text
idle   : cube가 zone 위에 놓여 있음
held   : 어떤 robot이 cube를 들고 있음
moving : cube가 이동 중
picked : pick 완료 후 place 전 상태
```

BT selection 단계에서는 다음 조건을 추가해야 한다.

```python
held_by = state.get("held_by", None)
status = state.get("status", "idle")

if held_by is not None:
    continue

if status in ["held", "moving", "picked"]:
    continue
```

이를 통해 다른 로봇이 아직 place하지 않은 cube를 또 다른 로봇이 pick하려는 문제를 줄일 수 있다.

---

## 6. closer_zone의 occupancy 문제

오늘 추가로 발견한 중요한 문제는 `closer_zone`이 이미 다른 cube로 점유되어 있을 수 있다는 점이다.

기존 로직은 주로 다음만 확인했다.

```text
다른 로봇이 같은 cube를 잡는가?
다른 로봇이 같은 current_zone에서 pick하는가?
다른 로봇이 같은 closer_zone으로 place하는가?
```

하지만 이 방식은 **이미 어떤 cube가 놓여 있는 zone**을 충분히 고려하지 못한다.

예를 들어 다음 상황을 생각할 수 있다.

```text
C1 current=10, goal=10
C2 current=9, goal=10
```

C1은 이미 goal zone 10에 있다. 하지만 C2 입장에서는 zone 10이 goal에 가까워지는 위치이기 때문에 `closer_zone=10`을 선택할 수 있다.

이 경우 C2를 zone 10에 place하면 C1과 C2가 같은 zone에 겹치는 문제가 발생한다.

따라서 `find_contributable_cube()`에서 candidate closer zone을 만들 때, 다른 cube가 이미 차지하고 있는 zone은 후보에서 제외하도록 수정하기로 했다.

핵심 로직은 다음과 같다.

```python
occupied_zones = set()

for other_cube_id, other_state in cube_states.items():
    if other_cube_id == cube_id:
        continue

    other_held_by = other_state.get("held_by", None)
    other_status = other_state.get("status", "idle")

    if other_held_by is not None:
        continue

    if other_status in ["held", "moving", "picked"]:
        continue

    occupied_zones.add(int(other_state["current"]))
```

그리고 closer zone 후보를 검사할 때 다음 조건을 추가한다.

```python
if zone in occupied_zones:
    continue
```

최종적으로 closer zone 후보는 다음 조건을 만족해야 한다.

```text
1. robot의 reachable zone 안에 있어야 한다.
2. 현재 cube의 current zone이 아니어야 한다.
3. goal까지의 Manhattan distance가 줄어들어야 한다.
4. 이미 다른 idle cube가 점유 중인 zone이 아니어야 한다.
5. 현재 cube 자체가 held/moving/picked 상태가 아니어야 한다.
```

---

## 7. synchronized swarm runner 방향

기존 9개 독립 프로세스 구조를 유지하는 대신, `py_bt_ros` 내부에 synchronized swarm runner를 추가하는 방향으로 정리했다.

중요한 점은 `py_bt_ros`를 완전히 버리는 것이 아니라, `py_bt_ros` 안에서 multi-agent 실행 방식을 바꾸는 것이다.

새 구조는 다음과 같다.

```text
main_swarm.py
  ↓
SwarmBTRunner
  ↓
Agent(/robot_1) ... Agent(/robot_9) 생성
  ↓
default_bt.xml 로드
  ↓
BT node를 phase 단위로 실행
```

즉, `default_bt.xml`은 여전히 source of truth로 사용한다.

기존에는 각 로봇이 전체 BT를 독립적으로 실행했다.

```text
R1: Select → Allocation → Reach → Pick → Reach → Place
R2: Select → Allocation → Reach → Pick → Reach → Place
...
```

새로운 방향은 다음과 같다.

```text
Phase 1: 모든 로봇에 대해 SelectContributableCube 실행
Phase 2: 모든 후보를 모아서 Central AllocationCheck 실행
Phase 3: winner 로봇들만 Reach/Pick/Place 실행
```

이렇게 하면 모든 로봇이 후보 계산을 마친 뒤 allocation이 수행되므로, 계산 순서에 따른 race condition을 줄일 수 있다.

---

## 8. main_swarm.py 추가

`py_bt_ros/main_swarm.py`를 추가하여 기존 `main.py`와 별도로 synchronized swarm execution을 실행할 수 있게 했다.

실행 방식은 다음과 같다.

```bash
cd ~/swarm-robot-bt/py_bt_ros
source /opt/ros/humble/setup.bash
source ~/swarm-robot-bt/ros2_ws/install/setup.bash

python3 main_swarm.py --config scenarios/swarm_robot/configs/config_swarm_robot.yaml
```

기존 9개 프로세스는 더 이상 실행하지 않는다.

```bash
pkill -f "python3 main.py"
```

---

## 9. modules/swarm_bt_runner.py 추가

`py_bt_ros/modules/swarm_bt_runner.py`를 추가하여 실제 synchronized swarm execution을 담당하도록 했다.

이 runner의 역할은 다음과 같다.

```text
1. config에서 robot 목록을 읽는다.
2. /robot_1 ~ /robot_9 Agent를 하나의 process 안에서 생성한다.
3. 각 Agent가 같은 default_bt.xml을 읽도록 한다.
4. default_bt.xml을 flatten하여 실행 node sequence를 얻는다.
5. SelectContributableCube를 모든 robot에 대해 먼저 실행한다.
6. 중앙 allocation을 수행한다.
7. winner robot들에 대해 execution phase를 실행한다.
```

이 구조를 통해 기존처럼 9개의 독립 process가 서로 다른 타이밍으로 BT를 실행하는 문제를 줄일 수 있다.

---

## 10. 중앙 allocation으로 전환

기존 `bt_nodes.py`의 `AllocationCheck`는 `/robot_i/next_move` topic을 기반으로 분산적으로 작동했다.

하지만 synchronized runner 안에서 이 distributed `AllocationCheck`를 그대로 호출하면 stale proposal 문제가 발생했다.

실제로 다음 문제가 확인되었다.

```text
R2가 R5를 이김
R5는 loser가 됨
그런데 R6가 R5의 이전 next_move를 보고 R5에게 막힘
```

예시는 다음과 같다.

```text
R2: C1 6 -> 7
R4: C1 6 -> 10
R5: C1 6 -> 11
R6: C2 7 -> 11
```

정상적으로는 다음처럼 되어야 한다.

```text
R2는 C1 group에서 winner
R4, R5는 R2에게 패배
R6는 C2를 옮기므로 R2와 conflict가 없으면 winner 가능
```

하지만 기존 distributed allocation에서는 R6가 R5의 stale next_move 때문에 막힐 수 있었다.

따라서 `SwarmBTRunner` 내부에서 중앙 allocation을 수행하도록 수정했다.

---

## 11. 중앙 greedy allocation 방식

중앙 allocation은 다음 규칙으로 정리했다.

```text
1. Select phase에서 SUCCESS한 robot들의 후보를 모두 모은다.
2. robot_id가 낮은 순서대로 후보를 검사한다.
3. 이미 선택된 winner들과 conflict가 없으면 winner로 채택한다.
4. 이미 선택된 winner와 conflict가 있으면 loser로 처리한다.
5. loser는 다른 후보를 막지 않는다.
```

이 방식의 핵심은 **이미 탈락한 robot이 다른 robot을 막지 못하게 하는 것**이다.

예를 들어 다음 후보가 있을 때:

```text
R2: C1 6 -> 7
R5: C1 6 -> 11
R6: C2 7 -> 11
```

connected component 방식으로 묶으면 R2, R5, R6가 연결될 수 있다.

하지만 우리가 원하는 것은 다음이다.

```text
R2 winner
R5 loser
R6는 R2와 직접 conflict가 없으면 winner 가능
```

따라서 connected component 방식보다 greedy winner selection 방식이 현재 scenario에 더 적합하다고 판단했다.

---

## 12. default_bt.xml 유지

중요한 요구사항은 `default_bt.xml`을 계속 사용해야 한다는 점이었다.

따라서 새 runner는 독립적인 Python 로직으로만 동작하는 것이 아니라, 기존 `default_bt.xml`을 읽고 그 구조를 기준으로 phase-wise 실행을 수행한다.

기대하는 BT 구조는 다음과 같다.

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="swarm_robot_identical_bt">
    <ReactiveSequence>
      <SelectContributableCube/>
      <AllocationCheck/>
      <Reach zone="{cube_current_zone}"/>
      <Pick cube="{target_cube}"/>
      <Reach zone="{closer_zone}"/>
      <Place zone="{closer_zone}"/>
    </ReactiveSequence>
  </BehaviorTree>
</root>
```

즉, BT 구조는 유지하되, execution scheduler를 multi-agent synchronized 방식으로 바꾼다.

---

## 13. config_swarm_robot.yaml 수정

`config_swarm_robot.yaml`에는 swarm runner용 설정을 추가했다.

예시는 다음과 같다.

```yaml
swarm:
  robots: [1, 2, 3, 4, 5, 6, 7, 8, 9]
  allocation_rounds: 8
```

기존 `agent.namespaces`는 단일 agent 실행에서는 의미가 있지만, `main_swarm.py`에서는 runner가 직접 `/robot_1`부터 `/robot_9`까지 Agent를 생성하므로 중요도가 낮아졌다.

---

## 14. sim_state의 중요성

이번 구조에서 `/sim_state`는 매우 중요하다.

각 로봇의 selection은 결국 현재 cube 위치와 robot 상태를 기준으로 수행된다.

따라서 `/sim_state`는 최소한 다음 정보를 제공해야 한다.

```json
{
  "cube_states": {
    "C1": {
      "current": 6,
      "goal": 16,
      "held_by": null,
      "status": "idle"
    }
  },
  "robot_states": {
    "2": {
      "holding": null,
      "status": "IDLE",
      "target_zone": null
    }
  }
}
```

특히 `held_by`와 `status`가 있어야 pick 중인 cube를 다른 robot이 다시 선택하는 문제를 줄일 수 있다.

---

## 15. 오늘 수정 또는 추가된 주요 파일

오늘 작업 흐름에서 중요하게 다룬 파일은 다음과 같다.

```text
py_bt_ros/main_swarm.py
py_bt_ros/modules/swarm_bt_runner.py
py_bt_ros/scenarios/swarm_robot/bt_nodes.py
py_bt_ros/scenarios/swarm_robot/configs/config_swarm_robot.yaml
py_bt_ros/scenarios/swarm_robot/default_bt.xml
ros2_ws/src/omx_sim/omx_sim/sim_action_server.py
ros2_ws/src/omx_sim/omx_sim/bt_action_server.py
free-swarm-robot-bt/
plan1.md
review1.md
```

각 파일의 의미는 다음과 같다.

```text
main_swarm.py
- synchronized swarm runner를 실행하는 entry point

modules/swarm_bt_runner.py
- 여러 Agent를 한 process 안에서 phase-wise로 실행하는 핵심 runner

bt_nodes.py
- SelectContributableCube, AllocationCheck, Pick, Place 등 기존 BT node 정의
- find_contributable_cube에 occupancy-aware logic 추가

config_swarm_robot.yaml
- swarm robot scenario 실행 설정
- robot list 및 allocation round 설정 추가

default_bt.xml
- 여전히 swarm BT 구조의 source of truth

sim_action_server.py
- /sim_state publish 및 실제 sim action 처리
- cube held_by/status 반영 필요

bt_action_server.py
- /bt/pick, /bt/place action server 제공

plan1.md
- 문제 정의 및 개선 계획 정리

review1.md
- 오늘 구현 및 디버깅 리뷰 정리
```

---

## 16. Git branch 정리

작업 브랜치는 `dev/freeform`을 사용하기로 했다.

현재 로컬에서 작업 중인 루트는 다음이다.

```bash
~/swarm-robot-bt
```

기존 `swarm-robot-bt/` 하위 폴더는 `free-swarm-robot-bt/`로 정리되었고, 이는 의도된 변경이다.

GitHub 대상 브랜치는 다음이다.

```text
https://github.com/boss123516/swarm-robot-bt/tree/dev/freeform
```

커밋 메시지 예시는 다음과 같이 정리했다.

```bash
git commit -m "Update plan1.md with required swarm BT changes"
```

또는 review 문서까지 포함할 경우:

```bash
git commit -m "Add review1.md for synchronized swarm BT implementation"
```

---

## 17. 현재까지의 결론

오늘 작업의 결론은 다음과 같다.

```text
기존 9개 독립 py_bt_ros process 방식은 synchronized swarm execution에 적합하지 않다.
```

따라서 `py_bt_ros`를 버리는 것이 아니라, `py_bt_ros` 내부에 synchronized swarm runner를 추가하는 방향이 더 적절하다.

정리하면 다음과 같다.

```text
기존:
9개의 독립 py_bt_ros process

변경:
1개의 main_swarm.py process
→ 내부에서 9개 Agent 생성
→ default_bt.xml 읽기
→ Select phase 전체 실행
→ Central Allocation phase 실행
→ Winner Execution phase 실행
```

이 구조는 다음 장점을 가진다.

```text
1. 모든 robot의 candidate 계산을 한 decision cycle에서 처리할 수 있다.
2. allocation이 process timing에 덜 의존한다.
3. stale next_move로 인해 loser가 다른 robot을 막는 문제를 줄일 수 있다.
4. default_bt.xml과 bt_nodes.py를 계속 활용할 수 있다.
5. 실험 및 디버깅 로그가 훨씬 명확해진다.
```

---

## 18. 다음에 해야 할 일

다음 작업은 다음 순서로 진행하면 된다.

```text
1. main_swarm.py가 정상적으로 default_bt.xml을 읽는지 확인한다.
2. SwarmBTRunner가 /robot_1 ~ /robot_9 Agent를 모두 생성하는지 확인한다.
3. Select phase에서 모든 robot의 후보가 먼저 계산되는지 확인한다.
4. Central AllocationCheck 로그가 뜨는지 확인한다.
5. R6가 stale R5 후보 때문에 막히지 않는지 확인한다.
6. find_contributable_cube에서 occupied closer_zone을 skip하는지 확인한다.
7. /sim_state에 held_by/status가 제대로 포함되는지 확인한다.
8. multi-cube task로 테스트한다.
```

테스트 명령 예시는 다음과 같다.

```bash
ros2 topic pub --once /task_spec std_msgs/msg/String \
"{data: '{\"cubes\":{\"C1\":{\"from_zone\":3,\"to_zone\":13},\"C2\":{\"from_zone\":1,\"to_zone\":10},\"C3\":{\"from_zone\":16,\"to_zone\":2}}}'}"
```

---

## 19. 요약

오늘의 핵심은 단순한 코드 수정이 아니라, swarm BT 실행 구조를 다시 정의한 것이다.

가장 중요한 변화는 다음 한 줄로 정리할 수 있다.

```text
독립적으로 9개 BT를 돌리는 구조에서,
default_bt.xml을 공유하는 하나의 synchronized swarm BT runner 구조로 전환한다.
```

이를 통해 multi-robot task allocation과 relay-style cube transport를 더 안정적으로 실험할 수 있는 기반을 마련하였다.