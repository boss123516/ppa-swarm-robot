# One-Step Generator 실행 메뉴얼


## 환경 설정

```bash
source /opt/ros/jazzy/setup.bash

export OPENAI_API_KEY="sk-..."
```

---

## 실행 순서

### 터미널 1 — 시뮬레이션 서버

```bash
cd ~/pybt_ros_grid_project
python grid_action_server.py --config config_robot_grid.yaml
```

pygame 창이 뜨면 정상.

---

### 터미널 2 — One-Step Generator (LLM → BT XML 생성)

```bash
cd ~/pybt_ros_grid_project

python experiments/one_step_bt_generator.py \
  --config config_robot_grid.yaml \
  --task "Move all boxes to their goal cells" \
  --output scenarios/robot_grid/input_bt.xml
```

명령을 직접 입력하고 싶으면 `--task`를 빼고 실행한다.

```bash
python experiments/one_step_bt_generator.py \
  --config config_robot_grid.yaml \
  --output scenarios/robot_grid/input_bt.xml
```

완료 시 LLM 통계 출력:

```text
[LLM Stats] Model: o4-mini
  Total calls       : 1
  Total tokens      : 3978
    - prompt        : 3306
    - completion    : 672
```

생성 파일:

```text
scenarios/robot_grid/input_bt.xml
```

---

### 터미널 3 — BT 실행 (ROS로 실제 로봇 동작)

```bash
cd ~/pybt_ros_grid_project
python main.py --config config_robot_grid.yaml
```

---

## config_robot_grid.yaml 설정

```yaml
agent:
  behavior_tree_xml: "input_bt.xml"   # One-Step Generator가 생성한 XML

bt_runner:
  generation_mode: "onestep"          # "pa_bt" | "llm_direct" | "step" | "recursive" | "onestep"
```

---

## 생성 파일

| 파일 | 설명 |
| --- | --- |
| `scenarios/robot_grid/input_bt.xml` | One-Step Generator가 생성한 BT XML |

---

## 파라미터 정리

| 파라미터 | 기본값 | 설명 |
| --- | --- | --- |
| `--config` | `config_robot_grid.yaml` | config 파일 경로 |
| `--task` | None | 자연어 명령. 생략하면 실행 중 입력 |
| `--output` | `scenarios/robot_grid/input_bt.xml` | 생성할 BT XML 경로 |
| `--random` | False | 랜덤 scene 생성. 현재 고정 `world.py` 실행과는 불일치 가능 |
| `--seed` | None | 랜덤 seed |

---


