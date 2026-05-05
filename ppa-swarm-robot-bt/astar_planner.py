"""
astar_planner.py
TaskSpec을 받아 A* 알고리즘으로 각 큐브의 relay 경로를 찾고,
로봇별 GlobalPlan을 생성하는 모듈.

변경사항:
    - 그리드 크기 adaptive (기본 4x4, 변경 가능)
    - 대각선 이동 지원 (8방향)
    - ADJACENT_ZONES, ZONE_NEIGHBORS 동적 계산
"""

import heapq
from typing import Optional

# -----------------------------------------------------------------------
# 그리드 설정 (여기만 바꾸면 전체 적용)
# 나중에 Sim에서 받아오도록 교체 예정
# -----------------------------------------------------------------------
GRID_SIZE: int = 4  # d x d 그리드


# -----------------------------------------------------------------------
# 동적 계산 함수들
# -----------------------------------------------------------------------
def get_grid_size() -> int:
    return GRID_SIZE


def set_grid_size(d: int) -> None:
    """Sim에서 그리드 크기를 받아올 때 호출."""
    global GRID_SIZE
    GRID_SIZE = d


def zone_to_rc(zone: int, d: int = None) -> tuple[int, int]:
    """zone 번호 → (row, col) 변환."""
    if d is None:
        d = GRID_SIZE
    row = (zone - 1) // d
    col = (zone - 1) % d
    return row, col


def rc_to_zone(row: int, col: int, d: int = None) -> int:
    """(row, col) → zone 번호 변환."""
    if d is None:
        d = GRID_SIZE
    return row * d + col + 1


def build_zone_neighbors(d: int = None) -> dict[int, list[int]]:
    """
    dxd 그리드 기준 zone 간 8방향 인접 관계 동적 생성.
    대각선 포함.
    """
    if d is None:
        d = GRID_SIZE
    neighbors = {}
    for zone in range(1, d * d + 1):
        r, c = zone_to_rc(zone, d)
        adj = []
        for dr in [-1, 0, 1]:
            for dc in [-1, 0, 1]:
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                if 0 <= nr < d and 0 <= nc < d:
                    adj.append(rc_to_zone(nr, nc, d))
        neighbors[zone] = adj
    return neighbors


def build_adjacent_zones(d: int = None) -> dict[int, list[int]]:
    """
    dxd 그리드 기준 로봇별 reachable zones 동적 생성.
    로봇은 (d-1)x(d-1) 배치, 각 로봇은 2x2 블록 커버.
    """
    if d is None:
        d = GRID_SIZE
    adjacent = {}
    robot_id = 1
    for ri in range(d - 1):
        for ci in range(d - 1):
            # 2x2 블록의 4개 zone
            zones = [
                rc_to_zone(ri,     ci,     d),
                rc_to_zone(ri,     ci + 1, d),
                rc_to_zone(ri + 1, ci,     d),
                rc_to_zone(ri + 1, ci + 1, d),
            ]
            adjacent[robot_id] = zones
            robot_id += 1
    return adjacent


# -----------------------------------------------------------------------
# A* 관련 함수들
# -----------------------------------------------------------------------
def _heuristic(a: int, b: int, d: int = None) -> float:
    """
    휴리스틱: 체비쇼프 거리 (대각선 이동 고려).
    max(|dr|, |dc|)
    """
    if d is None:
        d = GRID_SIZE
    ar, ac = zone_to_rc(a, d)
    br, bc = zone_to_rc(b, d)
    return max(abs(ar - br), abs(ac - bc))


def _get_robot_for_move(
    from_zone: int,
    to_zone: int,
    adjacent_zones: dict[int, list[int]],
) -> Optional[int]:
    """
    from_zone → to_zone 이동을 수행할 수 있는 로봇 ID 반환.
    두 zone이 모두 reachable_zones 안에 있는 로봇 중 첫 번째.
    """
    for robot_id, zones in adjacent_zones.items():
        if from_zone in zones and to_zone in zones:
            return robot_id
    return None


def _build_relay_graph(adjacent_zones: dict[int, list[int]]) -> dict[int, list[int]]:
    """
    로봇 reachability 기반 relay 이동 가능 그래프 생성.
    어떤 로봇이든 커버할 수 있는 (from_zone, to_zone) 쌍만 엣지로 포함.
    """
    d = GRID_SIZE
    graph: dict[int, list[int]] = {z: [] for z in range(1, d * d + 1)}
    for zones in adjacent_zones.values():
        for a in zones:
            for b in zones:
                if a != b and b not in graph[a]:
                    graph[a].append(b)
    return graph


def _astar(
    from_zone: int,
    to_zone: int,
    graph: dict[int, list[int]],
    d: int = None,
) -> Optional[list[int]]:
    """
    A* 알고리즘으로 from_zone → to_zone 최단 relay 경로 탐색.
    대각선 이동 포함.
    반환값: zone 번호 리스트 또는 None.
    """
    if d is None:
        d = GRID_SIZE

    if from_zone == to_zone:
        return [from_zone]

    open_set = [
        (_heuristic(from_zone, to_zone, d), 0, from_zone, [from_zone])
    ]
    visited: set[int] = set()

    while open_set:
        f, g, current, path = heapq.heappop(open_set)

        if current in visited:
            continue
        visited.add(current)

        if current == to_zone:
            return path

        for neighbor in graph.get(current, []):
            if neighbor not in visited:
                new_g = g + 1
                new_f = new_g + _heuristic(neighbor, to_zone, d)
                heapq.heappush(
                    open_set, (new_f, new_g, neighbor, path + [neighbor])
                )

    return None


# -----------------------------------------------------------------------
# 메인 함수
# -----------------------------------------------------------------------
def generate_global_plan(task_spec: dict, grid_size: int = None) -> dict:
    """
    TaskSpec을 받아 A* 기반 GlobalPlan을 생성.

    grid_size를 지정하면 해당 크기로 동적 계산.
    지정 안 하면 GRID_SIZE 전역 변수 사용.
    """
    d = grid_size or GRID_SIZE

    adjacent_zones = build_adjacent_zones(d)
    graph = _build_relay_graph(adjacent_zones)

    robot_tasks: dict[int, list[dict]] = {r: [] for r in range(1, (d - 1) ** 2 + 1)}
    reasoning_lines = []

    for cube_id, positions in task_spec["cubes"].items():
        from_zone = positions["from_zone"]
        to_zone = positions["to_zone"]

        path = _astar(from_zone, to_zone, graph, d)

        if path is None:
            reasoning_lines.append(f"{cube_id}: zone {from_zone} → {to_zone} 경로 없음")
            continue

        if len(path) == 1:
            reasoning_lines.append(f"{cube_id}: 이미 목표 zone에 있음")
            continue

        steps = list(zip(path[:-1], path[1:]))
        relay_robots = []

        for step_from, step_to in steps:
            robot_id = _get_robot_for_move(step_from, step_to, adjacent_zones)
            if robot_id is None:
                reasoning_lines.append(
                    f"{cube_id}: zone {step_from} → {step_to} 담당 로봇 없음"
                )
                break
            robot_tasks[robot_id].append({
                "cube_id": cube_id,
                "from_zone": step_from,
                "to_zone": step_to,
            })
            relay_robots.append(f"R{robot_id}(zone{step_from}→{step_to})")

        reasoning_lines.append(
            f"{cube_id}: {from_zone}→{to_zone} | 경로: {path} | relay: {' → '.join(relay_robots)}"
        )

    robot_plans = [
        {"robot_id": r, "tasks": tasks}
        for r, tasks in robot_tasks.items()
        if tasks
    ]

    return {
        "robot_plans": robot_plans,
        "reasoning": " / ".join(reasoning_lines),
    }