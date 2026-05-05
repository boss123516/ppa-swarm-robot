"""
modules/swarm_bt_runner.py
==========================

[ACTIVE RUNNER] py_bt_ros용 synchronized multi-agent BT runner.

이 파일은 아래 명령으로 실행할 때 사용된다.

    cd ~/swarm-robot-bt/py_bt_ros
    python3 main_swarm.py --config scenarios/swarm_robot/configs/config_swarm_robot.yaml

역할:
    - py_bt_ros의 main_swarm.py에서 호출되는 실제 swarm runner이다.
    - config_swarm_robot.yaml을 읽는다.
    - config의 scenario.environment와 agent.behavior_tree_xml을 기준으로 default_bt.xml 경로를 만든다.
    - Agent.create_behavior_tree(default_bt.xml)을 호출하여 XML BT를 실제 py_bt_ros BT 객체로 로드한다.
    - bt_nodes.py에 정의된 SelectContributableCube, AllocationCheck, Reach, Pick, Place 노드를 실제로 tick한다.

주의:
    - free-swarm-robot-bt/swarm_bt_runner.py와 이름이 비슷하지만 다른 파일이다.
    - 현재 main_swarm.py --config 실행 경로에서는 이 파일이 사용된다.
"""

from __future__ import annotations

import asyncio
import os
import signal
from typing import Dict, List, Optional, Tuple

from modules.base_bt_nodes import Status
from modules.utils import config


class SwarmBTRunner:
    def __init__(self, config_dict):
        self.config = config_dict

        # Sync config swarm.grid_size into environment before BT nodes are created.
        # bt_nodes.py reads GRID_SIZE from OMX_GRID_SIZE / GRID_SIZE.
        swarm_cfg = self.config.get("swarm", {})
        grid_size = swarm_cfg.get("grid_size", None)

        if grid_size is not None:
            os.environ["OMX_GRID_SIZE"] = str(grid_size)
            os.environ["GRID_SIZE"] = str(grid_size)
            print(f"[SwarmBTRunner] set GRID_SIZE from config: {grid_size}")

        self.bt_tick_rate = float(self.config["bt_runner"].get("bt_tick_rate", 1.0))
        self.tick_sleep = 1.0 / max(self.bt_tick_rate, 0.1)

        self.running = True
        self.paused = False

        self.robot_ids = self._parse_robot_ids()
        self.agents: Dict[int, object] = {}

        self.behavior_tree_xml = self._get_behavior_tree_xml_path()

        self._init_agents()

        # 모든 agent가 같은 default_bt.xml을 읽는다고 가정.
        # 첫 번째 agent의 tree에서 실행 node sequence를 추출한다.
        self.node_sequence = self._flatten_tree(self.agents[self.robot_ids[0]].tree)

        self._validate_default_bt_sequence()

        print("=" * 70)
        print("[SwarmBTRunner] initialized")
        print(f"  robots      : {self.robot_ids}")
        print(f"  bt_xml      : {self.behavior_tree_xml}")
        print("  bt_sequence : " + " -> ".join(node.name for node in self.node_sequence))
        print("=" * 70)

    # ------------------------------------------------------------------
    # Init helpers
    # ------------------------------------------------------------------
    def _parse_robot_ids(self) -> List[int]:
        """
        Robot id list 결정 우선순위:
            1. swarm.robots가 있으면 명시된 robot list 사용
            2. swarm.grid_size가 있으면 grid_size 기반 자동 계산
            3. OMX_GRID_SIZE / GRID_SIZE 환경변수 기반 자동 계산
            4. 기본값 4
        """
        swarm_cfg = self.config.get("swarm", {})

        robots = swarm_cfg.get("robots", None)
        if robots is not None:
            return [int(r) for r in robots]

        grid_size = int(
            swarm_cfg.get("grid_size")
            or os.getenv("OMX_GRID_SIZE")
            or os.getenv("GRID_SIZE")
            or "5"
        )

        total_robots = (grid_size - 1) ** 2
        return list(range(1, total_robots + 1))

    def _get_behavior_tree_xml_path(self) -> str:
        scenario_path = self.config["scenario"].get("environment").replace(".", "/")
        behavior_tree_xml = (
            f"{os.path.dirname(os.path.dirname(os.path.abspath(__file__)))}"
            f"/{scenario_path}/{self.config['agent']['behavior_tree_xml']}"
        )
        return behavior_tree_xml

    def _init_agents(self):
        # Import Agent only after GRID_SIZE has been synced into environment.
        # modules.agent imports scenario bt_nodes at import time, so importing it
        # at module top-level would freeze bt_nodes.GRID_SIZE before config is read.
        from modules.agent import Agent

        for robot_id in self.robot_ids:
            ns = f"/robot_{robot_id}"

            agent = Agent(ns)
            agent.create_behavior_tree(str(self.behavior_tree_xml))

            self.agents[robot_id] = agent

            print(f"[SwarmBTRunner] created Agent {ns}")

    def _flatten_tree(self, root_node) -> List:
        """
        default_bt.xml의 control node를 flatten해서 실제 실행 노드 sequence를 얻는다.

        예:
            ReactiveSequence
              SelectContributableCube
              AllocationCheck
              Reach
              Pick
              Reach
              Place

        반환:
            [SelectContributableCube, AllocationCheck, Reach, Pick, Reach, Place]
        """
        control_node_names = {
            "Sequence",
            "ReactiveSequence",
            "Fallback",
            "ReactiveFallback",
            "Selector",
            "Parallel",
        }

        result = []

        def walk(node):
            if hasattr(node, "children") and node.name in control_node_names:
                for child in node.children:
                    walk(child)
            else:
                result.append(node)

        walk(root_node)
        return result

    def _get_agent_sequence(self, robot_id: int) -> List:
        return self._flatten_tree(self.agents[robot_id].tree)

    def _validate_default_bt_sequence(self):
        names = [node.name for node in self.node_sequence]

        required = [
            "SelectContributableCube",
            "AllocationCheck",
            "Pick",
            "Place",
        ]

        for req in required:
            if req not in names:
                raise RuntimeError(
                    f"default_bt.xml must include <{req}/> node. "
                    f"Loaded sequence={names}"
                )

        select_idx = names.index("SelectContributableCube")
        allocation_idx = names.index("AllocationCheck")
        pick_idx = names.index("Pick")
        place_idx = names.index("Place")

        if not (select_idx < allocation_idx < pick_idx < place_idx):
            raise RuntimeError(
                "Unsupported default_bt.xml order. Expected "
                "SelectContributableCube -> AllocationCheck -> Pick -> Place. "
                f"Loaded sequence={names}"
            )

    # ------------------------------------------------------------------
    # Sequence lookup
    # ------------------------------------------------------------------
    def _find_node_index(self, name: str) -> int:
        names = [node.name for node in self.node_sequence]

        if name not in names:
            raise RuntimeError(f"Node {name} not found in default_bt.xml sequence={names}")

        return names.index(name)

    def _get_node_for_agent(self, robot_id: int, index: int):
        seq = self._get_agent_sequence(robot_id)
        return seq[index]

    # ------------------------------------------------------------------
    # Synchronized phases
    # ------------------------------------------------------------------
    async def _run_select_phase(self) -> Dict[int, Status]:
        """
        SelectContributableCube를 모든 agent에 대해 먼저 실행한다.

        여기서 중요한 점:
            R3가 먼저 Select를 끝내도 바로 AllocationCheck로 가지 않는다.
            모든 robot에 대해 Select phase가 끝난 뒤에만 Allocation phase로 넘어간다.
        """
        select_idx = self._find_node_index("SelectContributableCube")
        statuses: Dict[int, Status] = {}

        print("\n[PHASE] SelectContributableCube for all robots")

        for robot_id in self.robot_ids:
            agent = self.agents[robot_id]
            node = self._get_node_for_agent(robot_id, select_idx)

            status = await node.run(agent, agent.blackboard)
            statuses[robot_id] = status

            ctx = agent.blackboard.get("__swarm_ctx", {})
            cube_states = ctx.get("cube_states", {}) if isinstance(ctx, dict) else {}

            target_cube = agent.blackboard.get("target_cube")
            current_zone = agent.blackboard.get("cube_current_zone")
            closer_zone = agent.blackboard.get("closer_zone")
            blocked_by = agent.blackboard.get("blocked_by_robot")

            print(
                f"  R{robot_id}: Select -> {status.name}, "
                f"cubes={list(cube_states.keys())}, "
                f"assignment={target_cube}:{current_zone}->{closer_zone}, "
                f"blocked_by={blocked_by}"
            )

        return statuses
    def _get_candidate_from_blackboard(self, robot_id: int):
        """
        SelectContributableCube가 agent.blackboard에 기록한 local assignment를 읽는다.
        """
        agent = self.agents[robot_id]
        bb = agent.blackboard

        target_cube = bb.get("target_cube")
        current_zone = bb.get("cube_current_zone")
        closer_zone = bb.get("closer_zone")

        if target_cube is None or current_zone is None or closer_zone is None:
            return None

        return {
            "robot_id": int(robot_id),
            "target_cube": str(target_cube),
            "current_zone": int(current_zone),
            "closer_zone": int(closer_zone),
        }

    def _central_conflict(self, a: dict, b: dict) -> bool:
        """
        중앙 allocation conflict 기준.

        기존 bt_nodes.py의 단순 기준을 사용:
            1. 같은 target_cube
            2. 같은 current_zone
            3. 같은 closer_zone
        """
        same_cube = str(a["target_cube"]) == str(b["target_cube"])
        same_current_zone = int(a["current_zone"]) == int(b["current_zone"])
        same_closer_zone = int(a["closer_zone"]) == int(b["closer_zone"])

        return same_cube or same_current_zone or same_closer_zone

    def _central_resolve_allocation(self, candidates: dict[int, dict]):
        """
        중앙 greedy allocation.

        규칙:
            robot_id 낮은 순서로 후보를 본다.
            이미 선택된 winner들과 conflict가 없으면 winner.
            conflict가 있으면 가장 낮은 conflicting winner에게 진다.

        중요한 이유:
            R5가 R2에게 졌다고 해서,
            R5와 closer_zone이 겹쳤던 R6까지 같이 죽이면 안 된다.

        예:
            R2: C1 6 -> 7
            R5: C1 6 -> 11
            R6: C2 7 -> 11

            R2 winner
            R5는 R2와 conflict라 loser
            R6는 R2와 conflict 없음
            → R6 winner
        """
        winners: dict[int, dict] = {}
        losers: dict[int, dict] = {}

        for robot_id in sorted(candidates.keys()):
            candidate = candidates[robot_id]

            conflicting_winner_ids = []

            for winner_id, winner_candidate in winners.items():
                if self._central_conflict(candidate, winner_candidate):
                    conflicting_winner_ids.append(winner_id)

            if not conflicting_winner_ids:
                winners[robot_id] = candidate
                continue

            winner_id = min(conflicting_winner_ids)

            losers[robot_id] = {
                "winner_id": winner_id,
                "candidate": candidate,
                "group": sorted(conflicting_winner_ids + [robot_id]),
            }

        return winners, losers

    def _clear_assignment_local_only(self, robot_id: int):
        """
        loser assignment를 local blackboard에서만 정리한다.
        기존 distributed next_move topic에는 의존하지 않는다.
        """
        agent = self.agents[robot_id]
        bb = agent.blackboard

        for key in [
            "target_cube",
            "cube_current_zone",
            "closer_zone",
            "allocation_announce_count",
        ]:
            if key in bb:
                del bb[key]

    async def _run_allocation_phase(
        self,
        select_statuses: Dict[int, Status],
    ) -> Dict[int, Status]:
        """
        중앙 synchronized AllocationCheck.

        중요:
            여기서는 bt_nodes.py의 distributed AllocationCheck를 직접 tick하지 않는다.

        이유:
            기존 AllocationCheck는 /robot_i/next_move topic 기반이라,
            loser의 stale proposal이 남아서 다른 robot을 잘못 막을 수 있다.

        예:
            R2 wins over R5.
            R5 is loser.
            But R6 sees stale R5 next_move and loses to R5.
            → 이 문제를 없애기 위해 중앙에서 한 번에 allocation한다.
        """
        statuses: Dict[int, Status] = {
            rid: Status.FAILURE
            for rid in self.robot_ids
        }

        active_robot_ids = [
            rid
            for rid, st in select_statuses.items()
            if st == Status.SUCCESS
        ]

        if not active_robot_ids:
            print("[PHASE] Central Allocation skipped: no selected robots")
            return statuses

        print("\n[PHASE] Central AllocationCheck")

        candidates: dict[int, dict] = {}

        for robot_id in active_robot_ids:
            candidate = self._get_candidate_from_blackboard(robot_id)

            if candidate is None:
                statuses[robot_id] = Status.FAILURE
                print(f"  R{robot_id}: no candidate on blackboard")
                continue

            candidates[robot_id] = candidate

            print(
                f"  R{robot_id} candidate: "
                f"{candidate['target_cube']} "
                f"{candidate['current_zone']} -> {candidate['closer_zone']}"
            )

        winners, losers = self._central_resolve_allocation(candidates)

        print("  winners:", sorted(winners.keys()))

        for winner_id, candidate in winners.items():
            statuses[winner_id] = Status.SUCCESS

            print(
                f"    R{winner_id} WIN: "
                f"{candidate['target_cube']} "
                f"{candidate['current_zone']} -> {candidate['closer_zone']}"
            )

        for loser_id, info in losers.items():
            winner_id = int(info["winner_id"])
            group = info["group"]
            candidate = info["candidate"]

            statuses[loser_id] = Status.RUNNING

            # loser는 이번 cycle에서 실행하면 안 되므로 local assignment 제거
            self._clear_assignment_local_only(loser_id)

            # 다음 Select phase에서 winner 종료를 기다릴 수 있도록 기록
            agent = self.agents[loser_id]
            agent.blackboard["blocked_by_robot"] = winner_id
            agent.blackboard["blocked_wait_ticks"] = 0

            print(
                f"    R{loser_id} LOSE: winner=R{winner_id}, "
                f"candidate={candidate['target_cube']} "
                f"{candidate['current_zone']} -> {candidate['closer_zone']}, "
                f"group={group}"
            )

        return statuses
    
    async def _run_execution_for_robot(self, robot_id: int) -> Tuple[int, Status]:
        """
        AllocationCheck 이후 노드들을 해당 robot에 대해 순차 실행한다.

        default_bt.xml 기준:
            Reach -> Pick -> Reach -> Place

        각 ActionWithROSAction은 RUNNING을 여러 tick 반환하므로,
        SUCCESS/FAILURE가 나올 때까지 같은 node를 반복 tick한다.
        """
        allocation_idx = self._find_node_index("AllocationCheck")
        seq = self._get_agent_sequence(robot_id)
        agent = self.agents[robot_id]

        print(f"\n[EXECUTE] R{robot_id} start")

        for node in seq[allocation_idx + 1:]:
            while self.running:
                status = await node.run(agent, agent.blackboard)

                print(f"  R{robot_id}: {node.name} -> {status.name}")

                if status == Status.SUCCESS:
                    break

                if status == Status.FAILURE:
                    print(f"  R{robot_id}: execution failed at {node.name}")
                    return robot_id, Status.FAILURE

                await asyncio.sleep(self.tick_sleep)

        print(f"[EXECUTE] R{robot_id} complete")
        return robot_id, Status.SUCCESS

    async def _run_execution_phase(
        self,
        allocation_statuses: Dict[int, Status],
    ) -> Dict[int, Status]:
        """
        Allocation SUCCESS인 robot들을 동시에 실행한다.
        """
        winners = [
            rid
            for rid, st in allocation_statuses.items()
            if st == Status.SUCCESS
        ]

        if not winners:
            print("[PHASE] Execution skipped: no winners")
            return {}

        print("\n[PHASE] Execute winners")
        print("  winners:", winners)

        tasks = [
            asyncio.create_task(self._run_execution_for_robot(rid))
            for rid in winners
        ]

        results = await asyncio.gather(*tasks)

        return {rid: st for rid, st in results}

    async def synchronized_step(self):
        """
        하나의 synchronized decision cycle.

        기존 agent.run_tree()를 robot별로 통째로 돌리지 않고,
        default_bt.xml에서 읽은 노드들을 phase별로 나눠서 실행한다.
        """
        print("\n" + "=" * 70)
        print("[NEW SYNCHRONIZED CYCLE]")        
        select_statuses = await self._run_select_phase()

        allocation_statuses = await self._run_allocation_phase(select_statuses)

        execution_statuses = await self._run_execution_phase(allocation_statuses)

        print("\n[CYCLE SUMMARY]")
        print("  Select:")
        for rid in self.robot_ids:
            print(f"    R{rid}: {select_statuses.get(rid).name}")

        print("  Allocation:")
        for rid in self.robot_ids:
            print(f"    R{rid}: {allocation_statuses.get(rid).name}")

        if execution_statuses:
            print("  Execution:")
            for rid, st in execution_statuses.items():
                print(f"    R{rid}: {st.name}")

        print("=" * 70)

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    async def loop(self):
        asyncio.get_event_loop().add_signal_handler(
            signal.SIGTERM,
            lambda: setattr(self, "running", False),
        )

        try:
            while self.running:
                if not self.paused:
                    await self.synchronized_step()

                await asyncio.sleep(self.tick_sleep)

        finally:
            self.close()

    def close(self):
        for agent in self.agents.values():
            try:
                agent.halt_tree()
            except Exception:
                pass