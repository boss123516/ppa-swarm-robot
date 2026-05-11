"""
modules/ppa_swarm_bt_runner.py
==============================

PPA용 synchronized-ish multi-agent BT runner.

Free-form runner는 default_bt.xml을 flatten해서
Select -> Allocation -> Execution phase로 나누어 실행한다.
그 방식은 action-sequence BT에는 좋지만, PPA_IdenticalBT.xml의
ReactiveFallback/ReactiveSequence 의미를 깨뜨릴 수 있다.

따라서 이 runner는 각 robot의 PPA IdenticalBT를 XML 구조 그대로 tick한다.
- AllGoalsSatisfied / ZoneFree / IsHolding / RobotAt 같은 PPA condition 유지
- ZoneFree 실패 시 PublishHelpRequest로 넘어가는 Fallback 의미 유지
- Reach/Pick/Place는 기존 bt_nodes.py의 ROS Action 경로 사용

실행:
    cd ~/swarm-robot-bt/py_bt_ros
    python3 main_swarm.py --config scenarios/swarm_robot_ppa/configs/config_swarm_robot.yaml
"""

from __future__ import annotations

import asyncio
import os
import signal
from typing import Dict, List

from modules.base_bt_nodes import Status


class PPASwarmBTRunner:
    def __init__(self, config_dict):
        self.config = config_dict

        swarm_cfg = self.config.get("swarm", {})
        grid_size = swarm_cfg.get("grid_size", None)
        if grid_size is not None:
            os.environ["OMX_GRID_SIZE"] = str(grid_size)
            os.environ["GRID_SIZE"] = str(grid_size)
            print(f"[PPASwarmBTRunner] set GRID_SIZE from config: {grid_size}")

        self.bt_tick_rate = float(self.config.get("bt_runner", {}).get("bt_tick_rate", 1.0))
        self.tick_sleep = 1.0 / max(self.bt_tick_rate, 0.1)
        self.running = True
        self.robot_ids = self._parse_robot_ids()
        self.agents: Dict[int, object] = {}
        self.behavior_tree_xml = self._get_behavior_tree_xml_path()

        self._init_agents()

        print("=" * 70)
        print("[PPASwarmBTRunner] initialized")
        print(f"  robots : {self.robot_ids}")
        print(f"  bt_xml : {self.behavior_tree_xml}")
        print("  mode   : full-tree tick; PPA fallback/sequence semantics preserved")
        print("=" * 70)

    def _parse_robot_ids(self) -> List[int]:
        swarm_cfg = self.config.get("swarm", {})
        robots = swarm_cfg.get("robots", None)
        if robots is not None:
            return [int(r) for r in robots]

        grid_size = int(
            swarm_cfg.get("grid_size")
            or os.getenv("OMX_GRID_SIZE")
            or os.getenv("GRID_SIZE")
            or "4"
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
        from modules.agent import Agent

        for robot_id in self.robot_ids:
            ns = f"/robot_{robot_id}"
            agent = Agent(ns)
            agent.create_behavior_tree(str(self.behavior_tree_xml))
            self.agents[robot_id] = agent
            print(f"[PPASwarmBTRunner] created Agent {ns}")

    async def _tick_robot(self, robot_id: int):
        agent = self.agents[robot_id]
        try:
            status = await agent.tree.run(agent, agent.blackboard)
            return robot_id, status
        except Exception as exc:
            print(f"[PPASwarmBTRunner] R{robot_id} tick error: {exc}")
            return robot_id, Status.FAILURE

    async def synchronized_step(self):
        print("\n" + "=" * 70)
        print("[PPA TREE TICK CYCLE]")

        tasks = [asyncio.create_task(self._tick_robot(rid)) for rid in self.robot_ids]
        results = await asyncio.gather(*tasks)

        print("[PPA CYCLE SUMMARY]")
        for rid, status in results:
            bb = self.agents[rid].blackboard
            print(
                f"  R{rid}: {status.name}, "
                f"task={bb.get('local_task_id')}, "
                f"assignment={bb.get('target_cube')}:{bb.get('cube_current_zone')}->{bb.get('closer_zone')}, "
                f"blocking={bb.get('blocking_object')}"
            )
        print("=" * 70)

    async def loop(self):
        try:
            asyncio.get_event_loop().add_signal_handler(
                signal.SIGTERM,
                lambda: setattr(self, "running", False),
            )
        except NotImplementedError:
            pass

        try:
            while self.running:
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
