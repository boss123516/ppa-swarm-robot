"""
BT Action Server
================
py_bt_ros로부터 고수준 BT 명령(BTPick/BTPlace/BTReach)을 받아
bt_motion_planner로 joint 시퀀스를 계산한 뒤,
sim_action_server로 낮은 수준의 joint 명령을 전달하는 중간 노드.

Architecture:
  py_bt_ros → [BTPick/BTPlace/BTReach] → this node → [Pick/Place/Reach] → sim_action_server

Usage:
  ros2 run omx_sim bt_action_server
"""

import sys
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from omx_sim_interfaces.action import Pick, Place, Reach
from omx_sim_interfaces.action import BTPick, BTPlace, BTReach

# bt_motion_planner 경로 추가
sys.path.append(os.path.expanduser('~/swarm-robot-bt/omx_bt_planner'))
from bt_motion_planner import get_pick_sequence, get_place_sequence, get_reach_sequence


class BTActionServer(Node):
    def __init__(self):
        super().__init__('bt_action_server')
        cb = ReentrantCallbackGroup()

        # ── 앞단: py_bt_ros로부터 받는 서버 ──────────────────
        ActionServer(self, BTPick,  'bt/pick',  self._handle_pick,  callback_group=cb)
        ActionServer(self, BTPlace, 'bt/place', self._handle_place, callback_group=cb)
        ActionServer(self, BTReach, 'bt/reach', self._handle_reach, callback_group=cb)

        # ── 뒷단: sim_action_server로 보내는 클라이언트 ───────
        self._pick_client  = ActionClient(self, Pick,  'pick',  callback_group=cb)
        self._place_client = ActionClient(self, Place, 'place', callback_group=cb)
        self._reach_client = ActionClient(self, Reach, 'reach', callback_group=cb)

        self.get_logger().info("BTActionServer ready: bt/pick, bt/place, bt/reach")

    # ── 스텝 하나를 sim_action_server로 전송 ─────────────────
    def _send_step(self, step, robot_id):
        """
        bt_motion_planner가 만든 step 하나를 sim_action_server로 전송한다.

        step 예:
            {
                "action": "reach" | "pick" | "place",
                "joints": [... 6개 ...],
                "duration": 1.0
            }

        반환:
            (True, "SUCCESS") 또는 (False, "FAIL_...")
        """
        action = step["action"]

        clients = {
            "pick": self._pick_client,
            "place": self._place_client,
            "reach": self._reach_client,
        }

        goal_types = {
            "pick": Pick,
            "place": Place,
            "reach": Reach,
        }

        if action not in clients:
            return False, f"UNKNOWN_ACTION:{action}"

        client = clients[action]
        goal_type = goal_types[action]

        if not client.wait_for_server(timeout_sec=5.0):
            return False, f"{action}_SERVER_NOT_AVAILABLE"

        msg = goal_type.Goal()
        msg.robot_id = int(robot_id)
        msg.joints = [float(v) for v in step["joints"]]
        msg.duration = float(step["duration"])

        self.get_logger().info(
            f"Send step → {action}: robot={robot_id}, "
            f"duration={msg.duration:.2f}, joints={msg.joints}"
        )

        # ------------------------------------------------------------
        # 1) goal 전송 후 goal_handle 대기
        #    주의: ActionServer callback 안에서 spin_until_future_complete를
        #    다시 호출하면 executor가 꼬일 수 있으므로 Event로 기다림.
        # ------------------------------------------------------------
        goal_event = threading.Event()
        goal_box = {"goal_handle": None, "error": None}

        def _on_goal_response(future):
            try:
                goal_box["goal_handle"] = future.result()
            except Exception as e:
                goal_box["error"] = e
            finally:
                goal_event.set()

        goal_future = client.send_goal_async(msg)
        goal_future.add_done_callback(_on_goal_response)

        if not goal_event.wait(timeout=10.0):
            return False, f"{action}_GOAL_RESPONSE_TIMEOUT"

        if goal_box["error"] is not None:
            return False, f"{action}_GOAL_RESPONSE_ERROR:{goal_box['error']}"

        goal_handle = goal_box["goal_handle"]

        if goal_handle is None:
            return False, f"{action}_GOAL_HANDLE_NONE"

        if not goal_handle.accepted:
            return False, f"{action}_REJECTED"

        # ------------------------------------------------------------
        # 2) result 대기
        # ------------------------------------------------------------
        result_event = threading.Event()
        result_box = {"result_wrapper": None, "error": None}

        def _on_result(future):
            try:
                result_box["result_wrapper"] = future.result()
            except Exception as e:
                result_box["error"] = e
            finally:
                result_event.set()

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(_on_result)

        # duration보다 조금 넉넉하게 기다림
        timeout_sec = max(200.0, float(step["duration"]) * 1.0)
        # timeout_sec = max(15.0, float(step["duration"]) + 2.0)
        # timeout_sec = max(2.0, float(step["duration"]) + 1.0)

        if not result_event.wait(timeout=timeout_sec):
            return False, f"{action}_RESULT_TIMEOUT"

        if result_box["error"] is not None:
            return False, f"{action}_RESULT_ERROR:{result_box['error']}"

        result_wrapper = result_box["result_wrapper"]

        if result_wrapper is None:
            return False, f"{action}_RESULT_NONE"

        result = result_wrapper.result

        self.get_logger().info(
            f"Low-level result ← {action}: robot={robot_id}, "
            f"success={result.success}, message={result.message}"
        )

        return bool(result.success), result.message    
    # ── 시퀀스 전체 실행 ─────────────────────────────────────
    def _execute_sequence(self, goal_handle, sequence, result_type):
        robot_id = goal_handle.request.robot_id

        self.get_logger().info(
            f"BT sequence start: robot={robot_id}, steps={len(sequence)}"
        )

        for i, step in enumerate(sequence):
            action = step["action"]

            feedback = result_type.Feedback()
            feedback.status = f"STEP_{i+1}/{len(sequence)}:{action.upper()}"
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f"BT sequence step {i+1}/{len(sequence)} start: "
                f"robot={robot_id}, action={action}"
            )

            ok, msg = self._send_step(step, robot_id)

            self.get_logger().info(
                f"BT sequence step {i+1}/{len(sequence)} done: "
                f"robot={robot_id}, action={action}, ok={ok}, msg={msg}"
            )

            if not ok:
                goal_handle.abort()
                r = result_type.Result()
                r.success = False
                r.message = msg

                self.get_logger().error(
                    f"BT sequence failed: robot={robot_id}, "
                    f"step={i+1}, action={action}, msg={msg}"
                )

                return r
        settle_time = 0.5

        self.get_logger().info(
            f"BT sequence complete: robot={robot_id}, "
            f"settling for {settle_time:.1f}s before SUCCESS"
        )

        time.sleep(settle_time)

        goal_handle.succeed()

        r = result_type.Result()
        r.success = True
        r.message = "OK_AFTER_FULL_SEQUENCE"
        return r
            # ── 각 Action 핸들러 ─────────────────────────────────────
    def _handle_pick(self, goal_handle):
        self.get_logger().info(
            f"BTPick 수신: robot={goal_handle.request.robot_id}, zone={goal_handle.request.zone_id}"
        )
        seq = get_pick_sequence(goal_handle.request.robot_id,
                                goal_handle.request.zone_id)
        return self._execute_sequence(goal_handle, seq, BTPick)

    def _handle_place(self, goal_handle):
        self.get_logger().info(
            f"BTPlace 수신: robot={goal_handle.request.robot_id}, zone={goal_handle.request.zone_id}"
        )
        seq = get_place_sequence(goal_handle.request.robot_id,
                                 goal_handle.request.zone_id)
        return self._execute_sequence(goal_handle, seq, BTPlace)

    def _handle_reach(self, goal_handle):
        self.get_logger().info(
            f"BTReach 수신: robot={goal_handle.request.robot_id}, zone={goal_handle.request.zone_id}"
        )
        seq = get_reach_sequence(goal_handle.request.robot_id,
                                 goal_handle.request.zone_id)
        return self._execute_sequence(goal_handle, seq, BTReach)


def main(args=None):
    import os
    rclpy.init(args=args)
    node = BTActionServer()
    # robot 수만큼 또는 그 이상의 thread가 필요. 7x7=36이면 넉넉히 64.
    num_threads = int(os.getenv("BT_EXECUTOR_THREADS", "64"))
    executor = MultiThreadedExecutor(num_threads=num_threads)
    executor.add_node(node)
    node.get_logger().info(f"Executor threads: {num_threads}")
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()