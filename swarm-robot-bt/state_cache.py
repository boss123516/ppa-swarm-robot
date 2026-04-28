"""
state_cache.py
MOCK_CUBE_STATE, PLANNED_MOVES 전역 dict를 대체하는 캐시 클래스.

- CubeStateCache   : /sim_state 토픽 → cube 위치 정보 보관
- PlannedMovesCache: /robot_{i}/planned_move 토픽 → 각 로봇의 목표 zone 보관

ROS2 subscriber 등록은 bt_runner.py가 담당.
캐시 객체만 만들어서 BT 노드에 주입하는 방식으로 사용.
"""

from __future__ import annotations


class CubeStateCache:
    """
    /sim_state 토픽에서 받은 cube 위치 정보를 캐싱.
    MOCK_CUBE_STATE 전역 dict 대체.

    데이터 형식:
        { "C1": {"current": 1, "goal": 11}, "C2": {"current": 5, "goal": 16} }
    """

    def __init__(self) -> None:
        self._data: dict[str, dict] = {}

    def update(self, cube_states: dict) -> None:
        """/sim_state 콜백에서 호출. 전체 갱신."""
        self._data.clear()
        self._data.update(cube_states)

    def get_all(self) -> dict[str, dict]:
        return dict(self._data)

    def is_empty(self) -> bool:
        return len(self._data) == 0

    def all_at_goal(self) -> bool:
        if self.is_empty():
            return False
        return all(s["current"] == s["goal"] for s in self._data.values())


class PlannedMovesCache:
    """
    각 로봇이 이번 tick에 이동하려는 closer_zone을 캐싱.
    PLANNED_MOVES 전역 dict 대체.

    데이터 형식:
        { robot_id: closer_zone }   예) { 1: 6, 3: 7 }

    쓰기: FindContributableCube 노드가 set() 호출
    읽기: SafetyCheck 노드가 get() 호출
    초기화: bt_runner가 tick 끝에 clear() 호출
    """

    def __init__(self) -> None:
        self._data: dict[int, int] = {}

    def set(self, robot_id: int, zone: int) -> None:
        self._data[robot_id] = zone

    def get(self, robot_id: int) -> int | None:
        return self._data.get(robot_id)

    def remove(self, robot_id: int) -> None:
        self._data.pop(robot_id, None)

    def clear(self) -> None:
        self._data.clear()

    def get_all(self) -> dict[int, int]:
        return dict(self._data)