"""
modules/ppa_swarm_bt_runner.py
==============================

PPA용 epoch-gated parallel BT runner.

목표:
    - 모든 robot의 PPA BT를 동시에 tick한다.
    - 단, tick을 단순 시간 주기로 계속 주지 않는다.
    - 하나의 Tick Epoch 안에서 발생한 일반 작업 + HelpRequest + Helper 작업을
      active_robots에 누적한다.
    - active_robots에 포함된 robot들이 모두 IDLE이 되고,
      blackboard assignment / active help request가 정리될 때까지
      다음 Tick Epoch로 넘어가지 않는다.

개념:
    Tick Epoch #1
        sub-tick 1: 모든 BT 동시 tick
        wait: 실제 움직이는 robot들이 IDLE 될 때까지 대기
        sub-tick 2: 같은 epoch 안에서 다시 모든 BT 동시 tick
        ...
        pending assignment/help request가 모두 사라지면 epoch 종료

실행:
    cd ~/swarm-robot-bt/py_bt_ros
    python3 main_swarm.py --config scenarios/swarm_robot_ppa/configs/config_swarm_robot.yaml
"""

from __future__ import annotations

import asyncio
import os
import signal
from typing import Dict, List, Set, Tuple

from modules.base_bt_nodes import Status


class PPASwarmBTRunner:
    def __init__(self, config_dict):
        self.config = config_dict

        # -------------------------------------------------------------
        # Grid config
        # -------------------------------------------------------------
        swarm_cfg = self.config.get("swarm", {})
        grid_size = swarm_cfg.get("grid_size", None)

        if grid_size is not None:
            os.environ["OMX_GRID_SIZE"] = str(grid_size)
            os.environ["GRID_SIZE"] = str(grid_size)
            print(f"[PPASwarmBTRunner] set GRID_SIZE from config: {grid_size}")

        # -------------------------------------------------------------
        # Runner config
        # -------------------------------------------------------------
        bt_cfg = self.config.get("bt_runner", {})
        ppa_cfg = self.config.get("ppa_runner", {})

        # epoch 간 최소 sleep. 실제 tick 허용은 active/pending 상태가 결정한다.
        self.bt_tick_rate = float(bt_cfg.get("bt_tick_rate", 1.0))
        self.tick_sleep = 1.0 / max(self.bt_tick_rate, 0.1)

        # BT tick 직후 action goal / sim_state 반영을 위한 grace time
        self.post_tick_grace = float(ppa_cfg.get("post_tick_grace", 0.5))

        # /sim_state polling 주기
        self.idle_poll_interval = float(ppa_cfg.get("idle_poll_interval", 0.2))

        # 물리 action이 너무 오래 걸릴 때 epoch 내부 wait timeout
        self.idle_wait_timeout = float(ppa_cfg.get("idle_wait_timeout", 30.0))

        # 하나의 Tick Epoch 안에서 허용할 최대 sub-tick 수
        self.max_subticks_per_epoch = int(ppa_cfg.get("max_subticks_per_epoch", 10))

        # sub-tick 사이 대기 시간
        self.subtick_interval = float(ppa_cfg.get("subtick_interval", 0.2))

        # timeout 시 강제로 다음 sub-tick/epoch를 진행할지 여부
        self.force_continue_on_timeout = bool(
            ppa_cfg.get("force_continue_on_timeout", True)
        )

        self.running = True
        self.paused = False

        self.robot_ids = self._parse_robot_ids()
        self.agents: Dict[int, object] = {}
        self.behavior_tree_xml = self._get_behavior_tree_xml_path()

        self._init_agents()

        self.epoch_count = 0
        self.active_robots: Set[int] = set()

        print("=" * 70)
        print("[PPASwarmBTRunner] initialized")
        print(f"  robots                    : {self.robot_ids}")
        print(f"  bt_xml                    : {self.behavior_tree_xml}")
        print("  mode                      : EPOCH-GATED PARALLEL FULL-TREE TICK")
        print(f"  bt_tick_rate              : {self.bt_tick_rate}")
        print(f"  min_epoch_sleep           : {self.tick_sleep:.2f}s")
        print(f"  post_tick_grace           : {self.post_tick_grace:.2f}s")
        print(f"  idle_poll_interval        : {self.idle_poll_interval:.2f}s")
        print(f"  idle_wait_timeout         : {self.idle_wait_timeout:.2f}s")
        print(f"  max_subticks_per_epoch    : {self.max_subticks_per_epoch}")
        print(f"  subtick_interval          : {self.subtick_interval:.2f}s")
        print(f"  force_continue_on_timeout : {self.force_continue_on_timeout}")
        print("=" * 70)

    # ------------------------------------------------------------------
    # Init helpers
    # ------------------------------------------------------------------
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
        # GRID_SIZE env가 설정된 뒤 import해야 bt_nodes.py가 올바른 GRID_SIZE를 읽는다.
        from modules.agent import Agent

        for robot_id in self.robot_ids:
            ns = f"/robot_{robot_id}"

            agent = Agent(ns)
            agent.create_behavior_tree(str(self.behavior_tree_xml))

            self.agents[robot_id] = agent

            print(f"[PPASwarmBTRunner] created Agent {ns}")

    # ------------------------------------------------------------------
    # Shared context helpers
    # ------------------------------------------------------------------
    def _get_any_swarm_ctx(self) -> dict:
        """
        bt_nodes.py의 ensure_swarm_context()가 blackboard에 저장한
        __swarm_ctx를 가져온다.

        모든 agent가 module-level shared dict reference를 공유하므로
        아무 agent에서 가져와도 된다.
        """
        for agent in self.agents.values():
            ctx = agent.blackboard.get("__swarm_ctx")
            if isinstance(ctx, dict):
                return ctx
        return {}

    def _get_shared_robot_states(self) -> dict:
        ctx = self._get_any_swarm_ctx()
        robot_states = ctx.get("robot_states", {})
        return robot_states if isinstance(robot_states, dict) else {}

    def _get_shared_help_requests(self) -> dict:
        ctx = self._get_any_swarm_ctx()
        help_requests = ctx.get("help_requests", {})
        return help_requests if isinstance(help_requests, dict) else {}

    def _get_robot_status(self, robot_id: int) -> str:
        robot_states = self._get_shared_robot_states()

        state = robot_states.get(str(robot_id), None)
        if state is None:
            state = robot_states.get(robot_id, None)

        if not isinstance(state, dict):
            return "UNKNOWN"

        return str(state.get("status", "UNKNOWN")).upper()

    def _robot_has_assignment(self, robot_id: int) -> bool:
        bb = self.agents[robot_id].blackboard
        return (
            bb.get("target_cube") is not None
            and bb.get("cube_current_zone") is not None
            and bb.get("closer_zone") is not None
        )

    def _robot_assignment_tuple(self, robot_id: int) -> str:
        bb = self.agents[robot_id].blackboard
        return (
            f"{bb.get('target_cube')}:"
            f"{bb.get('cube_current_zone')}->"
            f"{bb.get('closer_zone')}"
        )

    def _active_help_requests(self) -> dict:
        help_requests = self._get_shared_help_requests()

        active = {}

        for key, req in help_requests.items():
            if not isinstance(req, dict):
                continue

            if req.get("active", False):
                active[key] = req

        return active

    def _update_active_robots_from_blackboards(self):
        """
        현재 epoch에서 assignment를 가진 robot을 active_robots에 누적한다.

        일반 target 작업뿐 아니라 CLEAR_ZONE helper 작업도 여기 포함된다.
        """
        for rid in self.robot_ids:
            if self._robot_has_assignment(rid):
                self.active_robots.add(rid)

    def _update_active_robots_from_sim_state(self):
        """
        현재 epoch에서 실제 물리 action 중인 robot을 active_robots에 누적한다.
        """
        for rid in self.robot_ids:
            status = self._get_robot_status(rid)

            if status in ["UNKNOWN", ""]:
                continue

            if status != "IDLE":
                self.active_robots.add(rid)

    def _update_active_robots_from_help_requests(self):
        """
        active help request의 requester_robot을 active_robots에 포함한다.

        helper robot은 SelectContributableCube에서 assignment를 잡으면
        _update_active_robots_from_blackboards()에서 자동으로 추가된다.
        """
        active_help = self._active_help_requests()

        for _, req in active_help.items():
            requester = req.get("requester_robot")
            try:
                if requester is not None:
                    self.active_robots.add(int(requester))
            except Exception:
                pass

    def _refresh_active_robots(self):
        """
        active_robots는 epoch 동안 계속 누적된다.
        한번 들어간 robot은 epoch 종료 전까지 제거하지 않는다.
        """
        self._update_active_robots_from_blackboards()
        self._update_active_robots_from_sim_state()
        self._update_active_robots_from_help_requests()

    def _busy_active_robots(self) -> List[Tuple[int, str]]:
        """
        active_robots 중 실제 sim_state 기준으로 아직 IDLE이 아닌 robot 목록.
        """
        busy: List[Tuple[int, str]] = []

        for rid in sorted(self.active_robots):
            status = self._get_robot_status(rid)

            if status in ["UNKNOWN", ""]:
                continue

            if status != "IDLE":
                busy.append((rid, status))

        return busy

    def _pending_assignments(self) -> List[Tuple[int, str]]:
        """
        현재 blackboard에 남아 있는 assignment 목록.
        """
        pending: List[Tuple[int, str]] = []

        for rid in self.robot_ids:
            if self._robot_has_assignment(rid):
                pending.append((rid, self._robot_assignment_tuple(rid)))

        return pending

    def _has_pending_work(self) -> bool:
        """
        Tick Epoch을 끝내도 되는지 판단한다.

        같은 epoch 안에서 계속 subtick을 돌려야 하는 경우:
            1. 실제로 움직이는 robot이 아직 있음
            2. active help request가 남아 있음

        주의:
            pending_assignments만으로는 같은 epoch을 계속 돌리면 안 된다.
            assignment는 다음 tick epoch에서 이어서 처리할 수 있는 blackboard 상태다.
            이것까지 pending으로 보면 모든 robot이 IDLE인데도
            C1:1->6 같은 assignment 때문에 0.5초 루프가 무한 반복된다.
        """
        busy = self._busy_active_robots()
        active_help = self._active_help_requests()

        return bool(busy or active_help)
    # ------------------------------------------------------------------
    # Tick helpers
    # ------------------------------------------------------------------
    async def _tick_robot_once(self, robot_id: int) -> Tuple[int, Status]:
        agent = self.agents[robot_id]

        try:
            status = await agent.tree.run(agent, agent.blackboard)
            return robot_id, status

        except Exception as exc:
            print(f"[PPASwarmBTRunner] R{robot_id} tick error: {exc}")
            return robot_id, Status.FAILURE

    async def _tick_all_robots_once(self) -> List[Tuple[int, Status]]:
        """
        모든 robot의 BT를 동시에 1회 tick한다.
        """
        tasks = [
            asyncio.create_task(self._tick_robot_once(rid))
            for rid in self.robot_ids
        ]

        return await asyncio.gather(*tasks)

    async def _wait_until_current_actions_idle(self, label: str):
        """
        active_robots 중 실제 physical action이 끝날 때까지 기다린다.
        이 함수는 assignment/help_request가 남아 있어도 물리 motion만 끝나면 반환한다.
        """
        start_time = asyncio.get_event_loop().time()

        while self.running:
            self._refresh_active_robots()

            busy = self._busy_active_robots()

            if not busy:
                print(f"[PPA GATE] {label}: active robots are physically IDLE")
                return

            elapsed = asyncio.get_event_loop().time() - start_time

            print(
                f"[PPA GATE] {label}: waiting busy active robots={busy}, "
                f"elapsed={elapsed:.1f}s"
            )

            if elapsed >= self.idle_wait_timeout:
                msg = (
                    f"[PPA GATE] {label}: timeout {self.idle_wait_timeout:.1f}s "
                    f"while waiting busy={busy}"
                )

                if self.force_continue_on_timeout:
                    print(msg + " -> continue")
                    return

                print(msg + " -> keep waiting")

            await asyncio.sleep(self.idle_poll_interval)

    def _summarize_robot(self, robot_id: int, status: Status | None = None) -> str:
        bb = self.agents[robot_id].blackboard

        status_text = status.name if isinstance(status, Status) else "NA"

        return (
            f"R{robot_id}: tick_status={status_text}, "
            f"sim_status={self._get_robot_status(robot_id)}, "
            f"task={bb.get('local_task_id')}, "
            f"assignment={bb.get('target_cube')}:{bb.get('cube_current_zone')}->{bb.get('closer_zone')}, "
            f"blocking={bb.get('blocking_object')}, "
            f"blocked_by={bb.get('blocked_by_robot')}"
        )

    def _print_epoch_state(self, prefix: str):
        busy = self._busy_active_robots()
        pending_assignments = self._pending_assignments()
        active_help = self._active_help_requests()

        print(prefix)
        print(f"  active_robots      : {sorted(self.active_robots)}")
        print(f"  busy_active_robots : {busy}")
        print(f"  pending_assignments: {pending_assignments}")
        print(f"  active_help        : {list(active_help.keys())}")

    # ------------------------------------------------------------------
    # Main synchronized epoch
    # ------------------------------------------------------------------
    async def synchronized_step(self):
        """
        하나의 Tick Epoch.

        흐름:
            1. active_robots 초기화
            2. 모든 robot BT를 동시에 1회 tick
            3. tick 결과로 active_robots 누적
            4. 실제 움직이는 active robot이 IDLE 될 때까지 대기
            5. assignment/help_request가 남아 있으면 같은 epoch 안에서 다시 sub-tick
            6. pending work가 모두 사라지면 epoch 종료
        """
        self.epoch_count += 1
        self.active_robots = set()

        print("\n" + "=" * 70)
        print(f"[PPA TICK EPOCH #{self.epoch_count} START]")

        last_results: List[Tuple[int, Status]] = []

        for subtick in range(1, self.max_subticks_per_epoch + 1):
            if not self.running:
                break

            print("-" * 70)
            print(f"[PPA EPOCH #{self.epoch_count} | SUBTICK #{subtick}]")

            # ---------------------------------------------------------
            # 1. 모든 robot BT 동시 1회 tick
            # ---------------------------------------------------------
            results = await self._tick_all_robots_once()
            last_results = results

            # ---------------------------------------------------------
            # 2. tick 직후 active robot 누적
            # ---------------------------------------------------------
            self._refresh_active_robots()

            print("[PPA SUBTICK RESULT]")
            for rid, status in results:
                print("  " + self._summarize_robot(rid, status))

            self._print_epoch_state("[PPA EPOCH STATE AFTER TICK]")

            # ---------------------------------------------------------
            # 3. action goal / sim_state 반영 grace
            # ---------------------------------------------------------
            if self.post_tick_grace > 0.0:
                print(f"[PPA GATE] post_tick_grace {self.post_tick_grace:.2f}s")
                await asyncio.sleep(self.post_tick_grace)

            # ---------------------------------------------------------
            # 4. 이번 subtick에서 시작된 물리 action들이 끝날 때까지 대기
            # ---------------------------------------------------------
            await self._wait_until_current_actions_idle(
                label=f"epoch={self.epoch_count}, subtick={subtick}"
            )

            # ---------------------------------------------------------
            # 5. 대기 후 상태 갱신
            # ---------------------------------------------------------
            self._refresh_active_robots()
            self._print_epoch_state("[PPA EPOCH STATE AFTER IDLE WAIT]")

            # ---------------------------------------------------------
            # 6. pending work가 없으면 epoch 종료
            # ---------------------------------------------------------
            if not self._has_pending_work():
                print(
                    f"[PPA TICK EPOCH #{self.epoch_count} DONE] "
                    f"completed at subtick #{subtick}"
                )
                print("=" * 70)
                return

            print(
                f"[PPA TICK EPOCH #{self.epoch_count}] "
                f"pending work remains -> next subtick"
            )

            if self.subtick_interval > 0.0:
                await asyncio.sleep(self.subtick_interval)

        # max_subticks 초과
        print(
            f"[PPA TICK EPOCH #{self.epoch_count} WARNING] "
            f"max_subticks_per_epoch={self.max_subticks_per_epoch} reached"
        )

        self._print_epoch_state("[PPA EPOCH FINAL STATE]")

        print("[PPA LAST SUBTICK SUMMARY]")
        for rid, status in last_results:
            print("  " + self._summarize_robot(rid, status))

        print("=" * 70)

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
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