"""
bt_motion_planner.py
====================

Behavior Tree(BT)의 하이레벨 명령(Pick, Place, Reach)을
low-level joint sequence로 변환하는 motion sequence planner.

역할:
    BT-level action:
        Reach(robot_id, zone_id)
        Pick(robot_id, zone_id)
        Place(robot_id, zone_id)

    를 sim_action_server가 실행할 수 있는 low-level step sequence로 변환한다.

중요 설계:
    - 이 파일은 task allocation을 하지 않는다.
    - 이 파일은 BT XML을 생성하지 않는다.
    - 이 파일은 Pick / Place / Reach를 실제 joint target sequence로 펼친다.
    - BT 레벨에는 ReturnHome 노드를 넣지 않는다.
    - Pick은 pick + home 복귀까지 하나의 low-level sequence로 처리한다.
    - Place는 place + home 복귀 + gripper close까지 하나의 low-level sequence로 처리한다.

Gripper policy:
    - 기본 Home 상태는 gripper closed.
    - Pick 직전 접근 단계에서만 gripper open.
    - Pick 순간 gripper close.
    - Pick 후 home 복귀도 gripper closed 유지.
    - Place 접근은 gripper closed.
    - Place 순간 gripper open.
    - Place 후 home 복귀 후 gripper closed로 마무리.

Rotation policy:
    - Home 자세는 J1=0이며 오른쪽을 바라본다고 가정한다.
    - 상단 zone은 좌회전 방향, 즉 +각도로 접근한다.
    - 하단 zone은 우회전 방향, 즉 -각도로 접근한다.
    - 우상단: +45도
    - 좌상단: +135도
    - 우하단: -45도
    - 좌하단: -135도

Timing policy:
    - Pick sequence total duration  = 10.0 sec
    - Place sequence total duration = 10.0 sec
    - 45도 회전과 135도 회전의 duration을 동일하게 둔다.
    - 따라서 135도 회전은 45도 회전보다 빠른 각속도로 움직이며,
      전체 sequence time을 맞춘다.
    - 이 hardcoding은 simulation 안정화를 위한 것이다.

Grid scalability:
    - GRID_SIZE = d
    - TOTAL_ZONES = d x d
    - TOTAL_ROBOTS = (d - 1) x (d - 1)

Environment variables:
    - OMX_GRID_SIZE
    - GRID_SIZE

Examples:
    OMX_GRID_SIZE=4 -> 16 zones, 9 robots
    OMX_GRID_SIZE=5 -> 25 zones, 16 robots
"""

from __future__ import annotations

import math
import os


# ──────────────────────────────────────────────
# 환경 설정 및 로봇 상수
# ──────────────────────────────────────────────
CELL_SIZE = 0.4


def _read_grid_size() -> int:
    """
    Read grid size from environment.

    Preferred:
        OMX_GRID_SIZE

    Fallback:
        GRID_SIZE

    Default:
        4
    """
    raw = os.getenv("OMX_GRID_SIZE") or os.getenv("GRID_SIZE") or "4"

    try:
        grid_size = int(raw)
    except ValueError as exc:
        raise ValueError(
            f"Invalid grid size value: {raw}. "
            "Use an integer such as 4, 5, 6, or 7."
        ) from exc

    if grid_size < 2:
        raise ValueError("GRID_SIZE must be at least 2.")

    return grid_size


GRID_SIZE = _read_grid_size()
ROBOT_GRID_SIZE = GRID_SIZE - 1
TOTAL_ZONES = GRID_SIZE * GRID_SIZE
TOTAL_ROBOTS = ROBOT_GRID_SIZE * ROBOT_GRID_SIZE


# ──────────────────────────────────────────────
# 조인트 / 그리퍼 상수
# ──────────────────────────────────────────────
# Grasp 자세 조인트 값 (J2, J3, J4, J5)
GRASP_J2 = 0.38
GRASP_J3 = 0.0
GRASP_J4 = 0.558
GRASP_J5 = 0.0

# 그리퍼 상태 값
GRIPPER_OPEN = 0.916
GRIPPER_CLOSE = 0.0

# 기본 대기 자세
# Home은 항상 gripper closed 기준으로 둔다.
HOME_CLOSED = [0.0, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE]
HOME_OPEN = [0.0, 0.0, 0.0, 0.0, 0.0, GRIPPER_OPEN]

# 기존 코드 호환용 이름.
HOME = HOME_CLOSED


# ──────────────────────────────────────────────
# Duration policy
# ──────────────────────────────────────────────
# Pick total:
#   1.0 + 1.5 + 2.0 + 1.0 + 1.5 + 3.0 = 10.0 sec
PICK_HOME_WAIT_DURATION = 0.3
ROTATE_DURATION = 0.5
APPROACH_DURATION = 0.5
GRIPPER_ACTION_DURATION = 0.5
LIFT_DURATION = 0.5
RETURN_HOME_DURATION = 0.5

# Place total:
#   1.5 + 2.0 + 1.0 + 1.5 + 3.0 + 1.0 = 10.0 sec
HOME_GRIPPER_CLOSE_DURATION = 0.5

# Reach total:
#   1.0 + 1.5 + 2.0 + 2.5 = 7.0 sec
REACH_HOME_WAIT_DURATION = 0.3
REACH_RETURN_HOME_DURATION = 0.5


# ──────────────────────────────────────────────
# 내부 좌표 및 각도 계산 로직
# ──────────────────────────────────────────────
def _zone_center(zone_id: int) -> tuple[float, float]:
    """
    특정 zone의 중심 (x, y) 좌표를 계산한다.

    Zone numbering:
        row-major order

    4x4 example:
         1  2  3  4
         5  6  7  8
         9 10 11 12
        13 14 15 16
    """
    zone_id = int(zone_id)

    if zone_id < 1 or zone_id > TOTAL_ZONES:
        raise ValueError(
            f"zone_id out of range: zone_id={zone_id}, "
            f"valid=1~{TOTAL_ZONES}, GRID_SIZE={GRID_SIZE}"
        )

    idx = zone_id - 1
    col = idx % GRID_SIZE
    row = idx // GRID_SIZE

    x = col * CELL_SIZE + CELL_SIZE / 2
    y = (GRID_SIZE - 1 - row) * CELL_SIZE + CELL_SIZE / 2

    return x, y


def _robot_position(robot_id: int) -> tuple[float, float]:
    """
    특정 로봇의 베이스 (x, y) 좌표를 계산한다.

    d x d zone grid에서는 robot이 (d-1) x (d-1)로 배치된다.
    """
    robot_id = int(robot_id)

    if robot_id < 1 or robot_id > TOTAL_ROBOTS:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{TOTAL_ROBOTS}, GRID_SIZE={GRID_SIZE}"
        )

    idx = robot_id - 1
    col = idx % ROBOT_GRID_SIZE
    row = idx // ROBOT_GRID_SIZE

    x = (col + 1) * CELL_SIZE
    y = (GRID_SIZE - 1 - row) * CELL_SIZE

    return x, y


def _raw_j1(robot_id: int, zone_id: int) -> float:
    """
    Debug용 raw atan2 J1 계산.
    """
    zx, zy = _zone_center(zone_id)
    rx, ry = _robot_position(robot_id)

    return math.atan2(zy - ry, zx - rx)


def _calculate_j1(robot_id: int, zone_id: int) -> float:
    """
    해당 zone을 바라보기 위한 로봇의 J1, 즉 몸통 회전 각도를 계산한다.

    회전 방향 정책:
        - Home 자세는 J1=0이며 오른쪽을 바라본다고 가정한다.
        - 상단 zone은 좌회전(+각도)으로 접근한다.
        - 하단 zone은 우회전(-각도)으로 접근한다.
        - 각도는 45도 또는 135도로 강제 대칭화한다.

    기준:
        target zone이 robot 기준 우상단이면 +45도
        target zone이 robot 기준 좌상단이면 +135도
        target zone이 robot 기준 우하단이면 -45도
        target zone이 robot 기준 좌하단이면 -135도

    의도:
        45도 회전과 135도 회전의 duration은 동일하게 둔다.
        따라서 135도 회전은 45도 회전보다 약 3배 빠른 각속도로 움직이며,
        결과적으로 전체 Pick/Place sequence 시간이 맞춰진다.
    """
    zx, zy = _zone_center(zone_id)
    rx, ry = _robot_position(robot_id)

    dx = zx - rx
    dy = zy - ry

    eps = 1e-9

    if abs(dx) < eps or abs(dy) < eps:
        # 이론상 robot은 zone 모서리에 있고 zone center는 대각 방향에 있으므로
        # dx 또는 dy가 0이 되는 경우는 거의 없다.
        # 그래도 예외 상황에서는 atan2 fallback 사용.
        return math.atan2(dy, dx)

    # 상단 zone: 좌회전(+)
    if dy > 0:
        # 우상단
        if dx > 0:
            return math.radians(45.0)
        # 좌상단
        return math.radians(135.0)

    # 하단 zone: 우회전(-)
    # 우하단
    if dx > 0:
        return math.radians(-45.0)

    # 좌하단
    return math.radians(-135.0)


def _sequence_total_duration(sequence: list[dict]) -> float:
    """
    Debug용 sequence 총 duration 계산.
    """
    return sum(float(step["duration"]) for step in sequence)


def _reachable_zones_for_robot(robot_id: int) -> list[int]:
    """
    Debug용 reachable zone 계산.

    d x d grid에서 robot은 자신의 주변 2x2 zone을 담당한다.
    """
    robot_id = int(robot_id)

    if robot_id < 1 or robot_id > TOTAL_ROBOTS:
        raise ValueError(
            f"robot_id out of range: robot_id={robot_id}, "
            f"valid=1~{TOTAL_ROBOTS}, GRID_SIZE={GRID_SIZE}"
        )

    idx = robot_id - 1
    row = idx // ROBOT_GRID_SIZE
    col = idx % ROBOT_GRID_SIZE

    top_left = row * GRID_SIZE + col + 1

    return [
        top_left,
        top_left + 1,
        top_left + GRID_SIZE,
        top_left + GRID_SIZE + 1,
    ]


# ──────────────────────────────────────────────
# 하이레벨 명령 → 조인트 시퀀스 변환 함수들
# ──────────────────────────────────────────────
def get_pick_sequence(robot_id: int, zone_id: int) -> list[dict]:
    """
    Pick 명령에 대한 low-level 시퀀스를 반환한다.

    의도:
        Home(closed)
        → target 방향 회전(closed)
        → pick 위치 접근(open)
        → pick(close)
        → lift(close)
        → home(closed)

    총 duration:
        10.0 sec

    즉, Pick action은 물체를 잡고 home으로 복귀할 때까지 끝나지 않는다.
    """
    j1 = _calculate_j1(robot_id, zone_id)

    sequence = [
        # 1. Home에서는 항상 gripper closed
        {
            "action": "reach",
            "joints": HOME_CLOSED,
            "duration": PICK_HOME_WAIT_DURATION,
        },

        # 2. target zone 방향으로 회전, gripper closed 유지
        {
            "action": "reach",
            "joints": [j1, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE],
            "duration": ROTATE_DURATION,
        },

        # 3. pick 위치로 접근하면서 gripper open
        {
            "action": "reach",
            "joints": [
                j1,
                GRASP_J2,
                GRASP_J3,
                GRASP_J4,
                GRASP_J5,
                GRIPPER_OPEN,
            ],
            "duration": APPROACH_DURATION,
        },

        # 4. 실제 pick/attach 지점, gripper close
        {
            "action": "pick",
            "joints": [
                j1,
                GRASP_J2,
                GRASP_J3,
                GRASP_J4,
                GRASP_J5,
                GRIPPER_CLOSE,
            ],
            "duration": GRIPPER_ACTION_DURATION,
        },

        # 5. 물체를 든 상태로 lift, gripper closed 유지
        {
            "action": "reach",
            "joints": [j1, 0.1, 0.0, 0.2, 0.0, GRIPPER_CLOSE],
            "duration": LIFT_DURATION,
        },

        # 6. 물체를 든 상태로 home 복귀, gripper closed 유지
        {
            "action": "reach",
            "joints": HOME_CLOSED,
            "duration": RETURN_HOME_DURATION,
        },
    ]

    return sequence


def get_place_sequence(robot_id: int, zone_id: int) -> list[dict]:
    """
    Place 명령에 대한 low-level 시퀀스를 반환한다.

    의도:
        target 방향 회전(closed)
        → place 위치 접근(closed)
        → place(open)
        → lift(open)
        → home(open)
        → home(closed)

    총 duration:
        10.0 sec

    즉, Place action은 물체를 놓고 home으로 복귀한 뒤,
    마지막으로 gripper를 closed 상태로 복귀시킬 때까지 끝나지 않는다.
    """
    j1 = _calculate_j1(robot_id, zone_id)

    sequence = [
        # 1. 물체를 들고 target zone 방향으로 회전, gripper closed
        {
            "action": "reach",
            "joints": [j1, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE],
            "duration": ROTATE_DURATION,
        },

        # 2. 물체를 들고 place 위치로 접근, gripper closed
        {
            "action": "reach",
            "joints": [
                j1,
                GRASP_J2,
                GRASP_J3,
                GRASP_J4,
                GRASP_J5,
                GRIPPER_CLOSE,
            ],
            "duration": APPROACH_DURATION,
        },

        # 3. 실제 place/detach 지점, gripper open
        {
            "action": "place",
            "joints": [
                j1,
                GRASP_J2,
                GRASP_J3,
                GRASP_J4,
                GRASP_J5,
                GRIPPER_OPEN,
            ],
            "duration": GRIPPER_ACTION_DURATION,
        },

        # 4. 물체를 놓은 뒤 lift, gripper open 유지
        {
            "action": "reach",
            "joints": [j1, 0.1, 0.0, 0.2, 0.0, GRIPPER_OPEN],
            "duration": LIFT_DURATION,
        },

        # 5. gripper open 상태로 home 복귀
        {
            "action": "reach",
            "joints": HOME_OPEN,
            "duration": RETURN_HOME_DURATION,
        },

        # 6. home 위치에서 gripper close
        {
            "action": "reach",
            "joints": HOME_CLOSED,
            "duration": HOME_GRIPPER_CLOSE_DURATION,
        },
    ]

    return sequence


def get_reach_sequence(robot_id: int, zone_id: int) -> list[dict]:
    """
    Reach 명령에 대한 시퀀스를 반환한다.

    집지 않고 도달만 하므로 전부 'reach' 액션을 사용한다.
    기본 home 상태는 gripper closed로 유지한다.

    총 duration:
        7.0 sec
    """
    j1 = _calculate_j1(robot_id, zone_id)

    sequence = [
        # 1. Home에서는 gripper closed
        {
            "action": "reach",
            "joints": HOME_CLOSED,
            "duration": REACH_HOME_WAIT_DURATION,
        },

        # 2. target zone 방향으로 회전, gripper closed
        {
            "action": "reach",
            "joints": [j1, 0.0, 0.0, 0.0, 0.0, GRIPPER_CLOSE],
            "duration": ROTATE_DURATION,
        },

        # 3. target zone으로 도달, 단순 reach이므로 gripper closed 유지
        {
            "action": "reach",
            "joints": [
                j1,
                GRASP_J2,
                GRASP_J3,
                GRASP_J4,
                GRASP_J5,
                GRIPPER_CLOSE,
            ],
            "duration": APPROACH_DURATION,
        },

        # 4. Home으로 복귀, gripper closed
        {
            "action": "reach",
            "joints": HOME_CLOSED,
            "duration": REACH_RETURN_HOME_DURATION,
        },
    ]

    return sequence


# ──────────────────────────────────────────────
# Debug / validation
# ──────────────────────────────────────────────
if __name__ == "__main__":
    print(
        f"GRID_SIZE={GRID_SIZE}, "
        f"TOTAL_ZONES={TOTAL_ZONES}, "
        f"TOTAL_ROBOTS={TOTAL_ROBOTS}"
    )

    print("\nRobot positions:")
    for rid in range(1, TOTAL_ROBOTS + 1):
        print(f"  R{rid}: {_robot_position(rid)}")

    print("\nZone centers:")
    print(f"  zone 1: {_zone_center(1)}")
    print(f"  zone {TOTAL_ZONES}: {_zone_center(TOTAL_ZONES)}")

    print("\nReachable zone J1 angles:")
    for rid in range(1, TOTAL_ROBOTS + 1):
        print(f"R{rid}:")
        for zid in _reachable_zones_for_robot(rid):
            raw = math.degrees(_raw_j1(rid, zid))
            fixed = math.degrees(_calculate_j1(rid, zid))
            print(f"  zone {zid}: raw={raw:.1f} deg, fixed={fixed:.1f} deg")

    pick = get_pick_sequence(1, 1)
    place = get_place_sequence(1, 1)
    reach = get_reach_sequence(1, 1)

    print("\nExample pick sequence R1 zone1:")
    for step in pick:
        print(step)
    print(f"Pick total duration: {_sequence_total_duration(pick):.1f}s")

    print("\nExample place sequence R1 zone1:")
    for step in place:
        print(step)
    print(f"Place total duration: {_sequence_total_duration(place):.1f}s")

    print("\nExample reach sequence R1 zone1:")
    for step in reach:
        print(step)
    print(f"Reach total duration: {_sequence_total_duration(reach):.1f}s")