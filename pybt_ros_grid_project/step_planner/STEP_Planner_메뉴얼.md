# STEP Planner 실행 메뉴얼


## 환경 설정

```bash
source /opt/ros/jazzy/setup.bash

export OPENAI_API_KEY="sk-..."
export RG_STEP_MODEL="o4-mini"
export RG_STEP_REASONING_EFFORT="low"     # low / medium / high
export OPENAI_SERVICE_TIER="flex"
export RG_STEP_DECOMPOSE_MAX_TOKENS=3000
export RG_STEP_LEAF_MAX_TOKENS=3000
```

---

## 실행 순서

### 터미널 1 — 시뮬레이션 서버

```bash
cd ~/pybt_ros_grid_project
python grid_action_server.py --config config_robot_grid.yaml
```

pygame 창이 뜨면 정상.

### 터미널 2 — Task Interpreter (자연어 → task JSON)

```bash
cd ~/pybt_ros_grid_project/step_planner
python task_interpreter.py > tmp_task.json
명령 입력
cat tmp_task.json  # 확인
```

### 터미널 3 — STEP 플래너 (LLM → BT XML 생성)

```bash
cd ~/pybt_ros_grid_project/step_planner

# 순차 BT
python step_runner.py \
  --task-file tmp_task.json \
  --max-total-iterations 120 \
  --output-json result_step.json \
  --output-xml step_bt.xml
```

완료 시 LLM 통계 출력:

```
[LLM 통계]
  총 호출 횟수       : 51
  총 tokens          : 151502
  평균 tokens        : 2970.6
```

### 터미널 4 — BT 실행 (ROS로 실제 로봇 동작)

```bash
cd ~/pybt_ros_grid_project

# step_bt.xml 복사
cp step_planner/step_bt.xml scenarios/robot_grid/step_bt.xml

# config 확인 후 실행
python main.py --config config_robot_grid.yaml
```

---

## config_robot_grid.yaml 설정

```yaml
agent:
  behavior_tree_xml: "step_bt.xml"   # STEP 모드

bt_runner:
  generation_mode: "step"            # "pa_bt" | "llm_direct" | "step"
```

---


## 파라미터 정리

| 파라미터 | 기본값 | 설명 |
| --- | --- | --- |
| `--max-total-iterations` | 80 | 최대 LLM 호출 횟수 (3×3: 120, 5×5: 150 권장) |
| `--max-depth` | 8 | subgoal tree 최대 깊이 |
| `--parallel` | False | 병렬 BT XML 생성 |
| `RG_STEP_MODEL` | o4-mini | OpenAI 모델 |
| `RG_STEP_REASONING_EFFORT` | low | reasoning 깊이 (low / medium / high) |
| `RG_STEP_DECOMPOSE_MAX_TOKENS` | 3000 | Decomposer 최대 출력 토큰 |
| `RG_STEP_LEAF_MAX_TOKENS` | 3000 | Terminator 최대 출력 토큰 |

---

