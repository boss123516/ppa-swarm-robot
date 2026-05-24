# Recursive LLM-BT 실행 메뉴얼


## 환경 설정

```bash
source /opt/ros/jazzy/setup.bash

export OPENAI_API_KEY="sk-..."
export RG_STEP_MODEL="o4-mini"
export RG_STEP_REASONING_EFFORT="low"     # low / medium / high
export OPENAI_SERVICE_TIER="flex"
```

---

## 실행 순서

### 터미널 1 — 시뮬레이션 서버

```bash
cd ~/pybt_ros_grid_project
python grid_action_server.py --config config_robot_grid.yaml
```

pygame 창이 뜨면 정상.

### 터미널 2 — Recursive 플래너 (LLM → BT XML 생성)

```bash
cd ~/pybt_ros_grid_project

# 이전 trace 로그 삭제
rm -f recursive/recursive_trace.jsonl

python recursive/recursive_runner.py \
  --command "Move all boxes to their goal cells" \
  --output-xml scenarios/robot_grid/recursive_bt.xml
```

완료 시 LLM 통계 출력:

```text
[LLM Stats] Model: o4-mini
  Total calls       : 60
  Total tokens      : 104295
    - prompt        : 65954
    - completion    : 38341
```


### 터미널 3 — BT 실행 (ROS로 실제 로봇 동작)

```bash
cd ~/pybt_ros_grid_project
python main.py --config config_robot_grid.yaml
```

---

## config_robot_grid.yaml 설정

```yaml
agent:
  behavior_tree_xml: "recursive_bt.xml"   # Recursive 모드

bt_runner:
  generation_mode: "recursive"            # "pa_bt" | "llm_direct" | "step" | "recursive"
```

---

## 생성 파일

| 파일 | 설명 |
| --- | --- |
| `scenarios/robot_grid/recursive_bt.xml` | 생성된 BT XML |
| `scenarios/robot_grid/recursive_bt.run_log.json` | 실험 로그, 토큰 수, LLM 호출 수, goal 정보 |
| `recursive/recursive_trace.jsonl` | HighLevel / MakePlan / PredictState / MakeTree / ParallelComposer 응답 로그 |

---

## 파라미터 정리

| 파라미터 | 기본값 | 설명 |
| --- | --- | --- |
| `--command` | 필수 | 자연어 명령 |
| `--output-xml` | `scenarios/robot_grid/recursive_bt.xml` | 생성할 BT XML 경로 |
| `--world-json` | None | 초기 world state JSON 파일. 없으면 `/state_publisher`를 한 번 읽음 |
| `RG_RECURSIVE_MAX_DEPTH` | 10 | recursive expansion 최대 깊이 |
| `RG_RECURSIVE_TRACE_PATH` | `recursive/recursive_trace.jsonl` | LLM 응답 trace 저장 경로 |
| `RG_STEP_MODEL` | o4-mini | OpenAI 모델 |
| `RG_STEP_REASONING_EFFORT` | low | reasoning 깊이 (low / medium / high) |

---
