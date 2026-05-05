# review1.md

# 5/5 수정 완료사항 리뷰 — plan1_ppa.md 기준

## 0. 작업 목적

이번 작업의 목적은 기존 `free-swarm-robot-bt` 기반 구조를 바탕으로, `plan1_ppa.md`에서 정의한 PPA-style Behavior Tree 개발 방향을 실제 코드 구조로 분리하고 검증하는 것이었다.

초기에는 A-1(Local Self-resolution)과 A-2(Help-request) 두 가지 방식을 모두 실험 대상으로 두었으나, 테스트 과정에서 A-1은 실험 설명과 구현 복잡도 대비 장점이 작다고 판단하였다. 최종적으로는 **A-2 Help-request 기반 구조를 단일 방향으로 채택**하는 것으로 정리하였다.

---

## 1. 기존 free-form 구조 정리

기존 free-form 구조에서는 다음과 같은 흐름을 기준으로 동작하였다.

```text
GlobalPlan
→ robot별 Instance-Specific Local BT 생성
→ IdenticalBT 생성
→ XML parse / node contract 검증
```

핵심적으로 `AllocationCheck`, `ContributionCheck`, `FindContributableCube` 계열 노드들이 존재하며, robot별 instance BT와 전체 identical BT의 역할을 구분하는 구조를 유지하였다.

이번 PPA 버전에서도 이 구조를 최대한 유지하되, 기존 free-form task execution을 PPA-style subtree로 교체하는 방향으로 진행하였다.

---

## 2. A-1 / A-2 방향성 검토

### 2.1 A-1 Local Self-resolution

A-1은 closer zone이 막혀 있을 때, allocation된 mover robot이 직접 blocking object를 치우고 다시 원래 task를 수행하는 방식이다.

초기 설계 구조는 다음과 같았다.

```text
PPA_MoveCubeToCloserZone_A1
├── ItemAt(target_cube, closer_zone)
└── SatisfyPreconditionsAndMove
    ├── EnsureCloserZonePlaceable
    │   ├── ZoneFree(closer_zone)
    │   └── ResolveBlockingObject(robot_id, closer_zone)
    ├── EnsureCubeIsHeld
    ├── EnsureRobotAtCloserZone
    └── Place
```

A-1의 장점은 target cube를 들기 전에 closer zone의 blocking 여부를 확인할 수 있다는 점이다.  
그러나 mover robot 하나가 blocker 제거와 target 이동을 모두 수행하므로 action duration이 길어지고, multi-robot coordination의 장점을 보여주기 어렵다는 문제가 있었다.

또한 테스트 과정에서 A-1과 A-2가 동일한 GlobalPlan을 공유하면, dummy cube가 별도 task로 robot 2에게 할당되는 문제가 발생하였다.  
A-1에서는 dummy cube가 task가 아니라 environment blocker로만 존재해야 하므로, 별도의 A-1 전용 planner 처리가 필요했다.

따라서 A-1은 최종 구현 방향에서 제외하였다.

---

### 2.2 A-2 Help-request 방식

A-2는 closer zone이 막혔을 때 mover가 직접 blocker를 치우지 않고, `PublishHelpRequest`를 통해 CLEAR_ZONE task를 생성하는 방식이다.

핵심 구조는 다음과 같다.

```text
PPA_MoveCubeToCloserZone_A2
├── ItemAt(target_cube, closer_zone)
└── SatisfyPreconditionsAndMove
    ├── EnsureCloserZonePlaceable
    │   ├── ZoneFree(closer_zone)
    │   └── PublishHelpRequest(robot_id, closer_zone)
    ├── EnsureCubeIsHeld
    ├── EnsureRobotAtCloserZone
    └── Place
```

A-2에서 중요한 점은 helper robot 전용 subtree를 따로 만들지 않는다는 것이다.  
Help request가 들어오면 `SelectContributableTask`에서 이를 일반 task 후보처럼 다루고, helper robot은 dummy/blocking object를 일반 cube처럼 이동한다.

즉 helper 입장에서는 다음과 같이 해석된다.

```text
도와준다
→ 새로운 CLEAR_ZONE task를 수행한다
```

최종적으로 A-2는 다음 구조로 통일하였다.

```text
Root
└── ReactiveFallback
    ├── AllGoalsSatisfied
    └── ReactiveSequence
        ├── UpdateSimState
        ├── SelectContributableTask
        ├── AllocationCheck
        └── PPA_MoveCubeToCloserZone_A2
```

---

## 3. 코드 수정 완료사항

## 3.1 `ppa_bt_generator.py` A-2 전용화

기존에는 A-1/A-2 generator를 따로 두는 방향으로 진행했으나, 최종적으로 A-2만 유지하기로 하면서 `ppa_bt_generator.py`를 A-2 전용 generator로 정리하였다.

수정 방향은 다음과 같다.

```text
ppa_bt_generator.py
→ A-2 전용 instance BT generator
→ ResolveBlockingObject 제거
→ PublishHelpRequest 기반 subtree 생성
→ 출력 폴더는 기존 free-form과 동일하게 PPA-Instance-Specific-Local-BTs 사용
```

출력 폴더는 다음으로 고정하였다.

```text
PPA-Instance-Specific-Local-BTs
```

생성 파일명은 다음과 같다.

```text
PPA_Instance_robot_1.xml
PPA_Instance_robot_2.xml
...
PPA_Instance_robot_9.xml
```

---

## 3.2 `step1_ppa_pipeline.py` A-2 단일 파이프라인으로 정리

기존에는 A-1/A-2 instance BT와 IdenticalBT를 모두 생성하는 구조였으나, 최종적으로 A-2 단일 구조로 정리하였다.

수정 방향은 다음과 같다.

```text
A-1 분기 제거
A-2 instance BT만 생성
A-2 IdenticalBT만 생성
PPA_IdenticalBT.xml로 출력 통일
기존 A-1/A-2 산출물 정리
```

최종 pipeline 흐름은 다음과 같다.

```text
TaskSpec 생성
→ GlobalPlan 생성
→ PPA-Instance-Specific-Local-BTs 생성
→ PPA_IdenticalBT.xml 생성
→ XML parse 및 node contract 검증
```

---

## 3.3 `ppa_bt_synthesizer.py` 역할 정리

`synthesizer`는 A-2 기준의 identical BT를 생성하는 방향으로 정리하였다.

IdenticalBT에는 다음 노드들이 포함된다.

```text
UpdateSimState
SelectContributableTask
AllocationCheck
PPA_MoveCubeToCloserZone_A2
```

노드 성격은 기존 free-form 기준을 최대한 유지한다.

```text
SelectContributableTask
→ task 후보를 선택하고 blackboard를 갱신하므로 Action 성격

AllocationCheck
→ 현재 robot이 winner인지 확인하므로 Condition 성격
```

---

## 4. 현재 테스트 TaskSpec

현재 Step 1 테스트용 TaskSpec은 다음 상황을 만든다.

```text
C1: zone 1 → zone 6
C2: zone 4 → zone 8
D1: zone 6 → zone 7
```

여기서 `D1`은 dummy cube이며, `C1`의 목표 zone인 6번 zone을 막고 있는 blocker 역할을 한다.

```text
C1을 6번 zone에 놓으려면
먼저 6번 zone에 있는 D1을 치워야 한다.
```

---

## 5. 현재 생성된 GlobalPlan

현재 테스트 결과 GlobalPlan은 다음과 같이 생성된다.

```text
Robot 1: C1을 zone 1에서 zone 6으로 이동
Robot 2: D1을 zone 6에서 zone 7로 이동
Robot 3: C2를 zone 4에서 zone 8로 이동
```

즉 A-2 구조에서는 다음과 같은 병렬 수행을 의도한다.

```text
Robot 1
→ C1을 pick하고 zone 6으로 이동

Robot 2
→ D1을 pick하고 zone 7로 이동하여 zone 6을 비움

Robot 3
→ C2를 zone 4에서 zone 8로 이동
```

이 구조는 A-2의 핵심인 help request / CLEAR_ZONE task 개념과 맞는다.

---

## 6. 테스트 중 발견한 문제와 해결

## 6.1 generator import 문제

처음에는 generator 파일명이 다음과 같이 되어 있었다.

```text
ppa_bt_generatorA-1.py
ppa_bt_generatorA-2.py
```

반면 pipeline은 다음 파일명을 기준으로 import하도록 되어 있었다.

```text
ppa_bt_generator_a1.py
ppa_bt_generator_a2.py
```

이 때문에 instance generator가 import되지 않아 다음 로그가 발생하였다.

```text
[SKIP] A-1 instance generator not found.
[SKIP] A-2 instance generator not found.
```

이후 A-2 단일 구조로 정리하면서 `ppa_bt_generator.py` 하나만 사용하는 방식으로 단순화하였다.

---

## 6.2 A-1/A-2 GlobalPlan 충돌 문제

A-1과 A-2가 같은 GlobalPlan을 사용하면서, A-1에서도 dummy cube `D1`이 robot 2에게 task로 할당되는 문제가 있었다.

A-1에서는 `D1`이 task가 아니라 blocker로 존재해야 하므로, 이 구조는 A-1의 의도와 맞지 않았다.

이 문제를 해결하기 위해 A-1을 제거하고, A-2 단일 방식으로 정리하였다.

---

## 6.3 Idle robot validation 문제

task가 없는 robot 4~9는 `AlwaysSuccess` 기반 idle BT가 생성되었다.  
하지만 validator가 모든 A-1 XML에 대해 `ResolveBlockingObject` 존재를 요구하면서 idle BT 검증이 실패하였다.

A-2 단일 구조로 변경하면서 해당 validation 문제도 함께 정리하였다.

---

## 7. 현재 기준 완료된 산출물

현재 완료된 산출물은 다음과 같다.

```text
ppa_bt_generator.py
step1_ppa_pipeline.py
ppa_bt_synthesizer.py
PPA_IdenticalBT.xml
PPA-Instance-Specific-Local-BTs/
step1_ppa_global_plan.json
```

생성되는 주요 XML은 다음과 같다.

```text
PPA_IdenticalBT.xml

PPA-Instance-Specific-Local-BTs/PPA_Instance_robot_1.xml
PPA-Instance-Specific-Local-BTs/PPA_Instance_robot_2.xml
PPA-Instance-Specific-Local-BTs/PPA_Instance_robot_3.xml
...
PPA-Instance-Specific-Local-BTs/PPA_Instance_robot_9.xml
```

---

## 8. 현재 구현 상태 요약

현재까지 완료된 부분은 다음과 같다.

```text
1. PPA Step 1용 TaskSpec 샘플 구성
2. GlobalPlan 생성 및 저장
3. A-2 기반 PPA instance BT 생성
4. A-2 기반 PPA IdenticalBT 생성
5. XML parse 검증
6. A-1 제거 및 A-2 단일 방향 확정
7. 출력 폴더명을 PPA-Instance-Specific-Local-BTs로 통일
```

---

## 9. 다음 단계

다음 단계에서는 생성된 XML이 실제 py_bt_ros runtime에서 기존 free-form과 동일한 방식으로 로드되는지 확인해야 한다.

우선순위는 다음과 같다.

```text
1. PPA_IdenticalBT.xml이 기존 bt_runner / bt_constructor에서 정상 로드되는지 확인
2. SelectContributableTask, AllocationCheck 노드 타입이 free-form 기준과 맞는지 확인
3. PublishHelpRequest 노드의 blackboard / topic 동작 정의
4. CLEAR_ZONE task가 SelectContributableTask 후보로 들어오는지 확인
5. Place 시점에서 ZoneFree 최종 safety check 추가
6. ROS / sim 연동 전 Python-only pipeline 검증 완료
```

---

## 10. 커밋 메시지 제안

```text
feat: implement A2-only PPA BT generation pipeline
```

또는 조금 더 설명적인 버전:

```text
feat: finalize A2 help-request PPA BT baseline
```

---

## 11. 요약

5/5 작업에서는 `plan1_ppa.md` 기준으로 PPA-style BT 생성 구조를 정리하고, A-1/A-2 비교를 거쳐 최종적으로 A-2 Help-request 기반 구조를 채택하였다.

현재 코드는 A-2 단일 방향으로 정리되었으며, dummy cube를 별도 전용 action으로 처리하지 않고 CLEAR_ZONE task로 일반화하는 구조를 따른다.

이제 Step 1 기준으로는 Python-only 환경에서 TaskSpec → GlobalPlan → Instance BT → IdenticalBT → XML validation까지 확인 가능한 baseline이 준비되었다.
