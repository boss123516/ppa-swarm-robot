import json


class WorldView:

    def __init__(self, blackboard):
        self._bb = blackboard
        self._state = blackboard.get("grid_state") or {}

    @property
    def pickup_cells(self):
        return self._bb.get("pickup_cells", {})

    def is_ready(self):
        """grid_state 수신 여부."""
        return bool(self._state)

    def predicates(self):
        """현재 월드 상태를 literal tuple 리스트로 반환."""
        preds = []

        for rid, cells in self._state.get("robot_reachable", {}).items():
            preds.extend(("canReach", rid, c) for c in cells)

        for bid, info in self._state.get("boxes", {}).items():
            if info.get("held_by"):
                preds.append(("holding", info["held_by"], bid))
            elif info.get("cell"):
                preds.append(("itemAt", bid, info["cell"]))

        for rid, cell in self.pickup_cells.items():
            preds.append(("pickedFrom", rid, cell))

        return preds

    def goals(self):
        """목표 literal 리스트. goal_cell이 None인 아이템(rock)은 제외."""
        return [
            ("itemAt", bid, info["goal_cell"])
            for bid, info in self._state.get("boxes", {}).items()
            if info.get("goal_cell")
        ]

    def format_pddl(self):
        """(:init ...) (:goal ...) 블록 문자열."""
        init = "\n  ".join(self._pred_to_str(p) for p in self.predicates())
        goal = "\n    ".join(self._pred_to_str(p) for p in self.goals())

        cell_reach = {}
        for rid, cells in self._state.get("robot_reachable", {}).items():
            for c in cells:
                cell_reach.setdefault(c, []).append(rid)
        reach_index = "\n  ".join(
            f"cell {c}: [{', '.join(sorted(cell_reach[c]))}]"
            for c in sorted(cell_reach)
        )

        static_obs = self._state.get("static_obstacles", [])
        static_lines = "  " + "\n  ".join(
            f"(isStaticObstacle {o['cell']})  ; {o['label']} — unreachable" for o in static_obs
        ) if static_obs else "  (none)"

        # rock은 goal_cell이 None인 item
        rocks = [
            (bid, info) for bid, info in self._state.get("boxes", {}).items()
            if info.get("goal_cell") is None
        ]
        rock_lines = "  " + "\n  ".join(
            f"{bid} at {info.get('cell') or 'held'}" for bid, info in rocks
        ) if rocks else "  (none)"

        return (
            f"(:init\n  {init}\n)\n\n"
            f"(:goal (and\n    {goal}\n))\n\n"
            f"REACH INDEX (authoritative — use directly, do NOT re-enumerate):\n  {reach_index}\n\n"
            f"STATIC OBSTACLES (unreachable cells — robot arm CANNOT reach these):\n{static_lines}\n\n"
            f"ROCKS (movable via pick & place — no fixed goal, clear from path as needed):\n{rock_lines}"
        )

    def format_json(self):
        robots = {}
        for rid, cells in self._state.get("robot_reachable", {}).items():
            robots[rid] = {"can_reach": sorted(cells)}

        held_by_to_origin = {}
        for rid, cell in self.pickup_cells.items():
            held_by_to_origin[rid] = cell

        boxes = {}
        rocks = {}
        for bid, info in self._state.get("boxes", {}).items():
            entry = {}
            held_by = info.get("held_by")
            if held_by:
                entry["held_by"] = held_by
                # box가 들려있다면, 그 box의 출처를 box 속성으로 노출
                # (로봇 위치 단서가 아닌 box history로 의미를 명확화)
                if held_by in held_by_to_origin:
                    entry["origin"] = held_by_to_origin[held_by]
            elif info.get("cell"):
                entry["at"] = info["cell"]

            if info.get("goal_cell"):
                entry["goal"] = info["goal_cell"]
                boxes[bid] = entry
            else:
                # goal 없는 아이템 = rock
                rocks[bid] = entry

        cell_reach = {}
        for rid, cells in self._state.get("robot_reachable", {}).items():
            for c in cells:
                cell_reach.setdefault(c, []).append(rid)
        reach_index = {c: sorted(cell_reach[c]) for c in sorted(cell_reach)}

        world = {
            "robots": robots,
            "boxes": boxes,
            "rocks": rocks,      # goal 없음 — pick & place로 치울 수 있음
            "reach_index": reach_index,
            "static_obstacles": self._state.get("static_obstacles", []),
        }
        return json.dumps(world, indent=2, sort_keys=True)

    @staticmethod
    def _pred_to_str(pred):
        return f"({pred[0]} {' '.join(str(a) for a in pred[1:])})"
