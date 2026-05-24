# Global BT Subtree Extractor — 구현 계획

## 목표

`globalbt.xml`에서 로봇별 서브트리를 추출해 개별 instance BT XML 파일을 생성한다.

- 입력: `results/{date}/{session}/globalbt.xml`
- 출력: `results/{date}/{session}/instance_bt/instance_bt_R0.xml` … `instance_bt_R8.xml`

---

## 전제: globalbt.xml 구조

PPA-BT가 생성하는 트리의 패턴:

```
ReactiveFallback                       ← 하나의 task 단위
  <post-condition node_id="...">       ← 달성 목표 (첫 번째 자식)
  ReactiveSequence                     ← 달성 방법 (두 번째 자식)
    [ReactiveFallback ...]             ← 선행 조건들
    Pick / Place / Reach               ← 실제 액션 (마지막 자식)
```

액션(Pick/Place/Reach)은 항상 **ReactiveSequence의 마지막 자식**으로 존재.  
`node_id` 패턴: `IsRobotAt_1,1_R0`, `IsHolding_dummy0_R0` → 끝이 `_RN`.  
`ItemAt_0,1_dummy0` 등 목표 조건은 robot_id 없음.

---

## 로봇 소유권 판단 기준

pure goal block과 relay block 모두 구조가 동일하다:

```
ReactiveFallback
  <post-condition>
  ReactiveSequence
    ReactiveFallback [post-condition 끝이 _Ri]
    ReactiveFallback [post-condition 끝이 _Ri]
    Action
```

따라서 **ReactiveSequence의 직접 자식 ReactiveFallback들의 첫 번째 자식 node_id가
모두 같은 `_Ri`로 끝나면 → 해당 RS의 부모 ReactiveFallback이 Ri의 블록**이다.

---

## 추출 시 pruning (다른 로봇 expansion 제거)

각 로봇의 블록 안에는 다른 로봇이 수행할 의존성 서브트리가 포함돼 있다.
추출할 때 해당 로봇이 직접 수행하지 않는 expansion을 잘라내고, 조건 리프만 남긴다.

### 규칙

ReactiveSequence의 자식 RF를 처리할 때:

- **post-condition이 `_Ri`로 끝남** → expansion(ReactiveSequence) 포함, 재귀
- **`_Ri`로 끝나지 않음** → RF 전체를 post-condition 리프 하나로 대체

### 예시 (R4)

```
추출 전:
  RF[IsHolding_purple_box_R4]
    ReactiveSequence
      RF[ItemAt_1,1_purple_box]          ← _R4 아님
        ReactiveSequence (R0의 Pick+Place)
      RF[IsRobotAt_1,1_R4]
      Pick

추출 후 (pruned):
  RF[IsHolding_purple_box_R4]
    ReactiveSequence
      ItemAt_1,1_purple_box              ← 리프만 남김 (R4가 기다리는 조건)
      RF[IsRobotAt_1,1_R4]
      Pick
```

---

## 알고리즘 (단일 패스 + 추출 시 pruning)

```
collect_blocks(root, robot_id, parent_map) → list[ET.Element]

1. 트리 전체 재귀 순회
   get_rs_robot(RS) == robot_id 인 ReactiveSequence 발견 시
     → parent_map[RS] (부모 RF, 원본 참조) 를 candidates에 추가

2. 중복 제거: id() 기준

3. ancestor 필터링 (원본 참조 기준):
   다른 candidate의 후손인 element 제거

4. 생존한 원본 블록마다 prune_block(block, robot_id) 호출
   → pruned deep copy 반환
```

---

## 함수 구조

```
ppa_planner/global_bt_extractor.py

parse_robot_from_node_id(node_id: str) → str | None
  └─ re.search(r'_(R\d+)$', node_id)

build_parent_map(root: ET.Element) → dict[ET.Element, ET.Element]
  └─ {child: parent} 매핑

get_rs_robot(rs_elem: ET.Element) → str | None
  └─ 직접 자식 RF들의 post-condition robot set이 {Ri} 하나면 Ri 반환

prune_block(block_rf, robot_id) → ET.Element
  └─ 최상위 RF 구조 보존, 내부 RS를 _prune_rs로 재귀 처리
     deep copy 반환

_prune_rs(rs, robot_id) → ET.Element
  └─ RF 자식 → _prune_rf 적용
     나머지(Action, 리프 조건) → deepcopy

_prune_rf(rf, robot_id) → ET.Element
  └─ post-condition이 _Ri → 구조 유지, RS 재귀
     post-condition이 _Ri 아님 → post-condition 리프 하나만 반환

collect_blocks(root, robot_id, parent_map) → list[ET.Element]
  └─ 후보 수집 → 중복 제거 → ancestor 필터링 → prune_block 적용 후 반환

build_instance_bt(robot_id, blocks) → ET.Element
  └─ blocks 0개: Parallel 안에 <AlwaysSuccess/>
     blocks N개: Parallel 안에 모두 배치
     최종 구조:
       ReactiveFallback
         AllGoalsSatisfied
         Parallel
           [blocks...]

save_instance_bt(robot_id, root_elem, output_dir) → None
  └─ minidom pretty print → instance_bt_R{N}.xml 저장

find_latest_globalbt(results_dir) → str
  └─ results/ 하위에서 가장 최근 globalbt.xml 경로 반환

generate_all(xml_path, total_robots=9) → None
  └─ globalbt.xml 파싱 → R0..R8 각각 collect_blocks → build → save
```

---

## 예상 출력

### R0

```xml
<ReactiveFallback>
  <AllGoalsSatisfied/>
  <Parallel>
    <ReactiveFallback>
      <ItemAt node_id="ItemAt_0,1_dummy0"/>
      <ReactiveSequence>
        <ReactiveFallback>
          <IsHolding node_id="IsHolding_dummy0_R0"/>
          <ReactiveSequence>
            <ItemAt node_id="ItemAt_1,1_dummy0"/>
            <ReactiveFallback>
              <IsRobotAt node_id="IsRobotAt_1,1_R0"/>
              ...
            </ReactiveFallback>
            <Pick/>
          </ReactiveSequence>
        </ReactiveFallback>
        <ReactiveFallback>
          <IsRobotAt node_id="IsRobotAt_0,1_R0"/>
          ...
        </ReactiveFallback>
        <Place/>
      </ReactiveSequence>
    </ReactiveFallback>
    <ReactiveFallback>
      <ItemAt node_id="ItemAt_1,1_purple_box"/>
      ...
    </ReactiveFallback>
  </Parallel>
</ReactiveFallback>
```

### R4 (R0 expansion 제거됨)

```xml
<ReactiveFallback>
  <AllGoalsSatisfied/>
  <Parallel>
    <ReactiveFallback>
      <ItemAt node_id="ItemAt_2,2_purple_box"/>
      <ReactiveSequence>
        <ReactiveFallback>
          <IsHolding node_id="IsHolding_purple_box_R4"/>
          <ReactiveSequence>
            <ItemAt node_id="ItemAt_1,1_purple_box"/>   <!-- 리프만 (R4가 기다리는 조건) -->
            <ReactiveFallback>
              <IsRobotAt node_id="IsRobotAt_1,1_R4"/>
              <ReactiveSequence>
                <IsCollisionFree node_id="IsCollisionFree_1,1_R4"/>
                <Reach/>
              </ReactiveSequence>
            </ReactiveFallback>
            <Pick/>
          </ReactiveSequence>
        </ReactiveFallback>
        <ReactiveFallback>
          <IsRobotAt node_id="IsRobotAt_2,2_R4"/>
          <ReactiveSequence>
            <IsCollisionFree node_id="IsCollisionFree_2,2_R4"/>
            <Reach/>
          </ReactiveSequence>
        </ReactiveFallback>
        <Place/>
      </ReactiveSequence>
    </ReactiveFallback>
  </Parallel>
</ReactiveFallback>
```

### 할당 없는 로봇

```xml
<ReactiveFallback>
  <AllGoalsSatisfied/>
  <Parallel>
    <AlwaysSuccess/>
  </Parallel>
</ReactiveFallback>
```

---

## 파일 위치

```
ppa_planner/
└── global_bt_extractor.py

results/{date}/{session}/
├── globalbt.xml
└── instance_bt/
    ├── instance_bt_R0.xml
    └── ... instance_bt_R8.xml
```

---

## 미결 사항

- `globalbt.xml`이 없거나 파싱 실패 시 예외 처리
- `total_robots` 파라미터로 그리드 크기에 따라 조정 가능하게
