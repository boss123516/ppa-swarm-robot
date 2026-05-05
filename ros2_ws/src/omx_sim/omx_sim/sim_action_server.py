"""
OMX Simulation Action Server
==============================
ROS2 Action Server that receives pick/place/reach commands
and executes them in the MuJoCo simulation.

Architecture:
  BT.xml / BT Runner → [ROS2 Action] → this node → MuJoCo

Additional role:
  /task_spec subscribe
      → dynamically spawn obj_task1~4 at source zones
      → show goal markers
  /sim_state publish
      → cube_states + zone_objects + robot_states
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from omx_sim_interfaces.action import Pick, Place, Reach
from std_msgs.msg import String

import json
import threading
import time
import sys
import os
import math

# Add the sim_manager path
sys.path.insert(0, os.path.expanduser("~/swarm-robot-bt/omx_multi_robot_sim/robotis_omx"))

from sim_manager import (
    SimManager,
    update_robot_motion,
    start_waypoints,
    GRID_SIZE,
    TOTAL_ROBOTS,
)
import mujoco
import mujoco.viewer


class SimActionServer(Node):
    """ROS2 node with Action Servers for pick, place, reach."""

    def __init__(self):
        super().__init__("sim_action_server")
        self.get_logger().info("Initializing OMX Simulation Action Server...")

        self.callback_group = ReentrantCallbackGroup()

        # ──────────────────────────────────────────────
        # Simulation
        # ──────────────────────────────────────────────
        scene_path = os.path.expanduser(
            "~/swarm-robot-bt/omx_multi_robot_sim/robotis_omx/multi_robot_scene.xml"
        )
        self.sim = SimManager(scene_path)

        # Add all robots according to GRID_SIZE.
        # 4x4 grid -> 9 robots
        # 5x5 grid -> 16 robots
        # 6x6 grid -> 25 robots
        # 7x7 grid -> 36 robots
        self.get_logger().info(
            f"Adding robots: GRID_SIZE={GRID_SIZE}, TOTAL_ROBOTS={TOTAL_ROBOTS}"
        )

        for rid in range(1, TOTAL_ROBOTS + 1):
            self.sim.add_robot(rid)
        # Thread lock for MuJoCo data access
        self._sim_lock = threading.RLock()

        # Viewer / sim thread state
        self._viewer = None
        self._sim_running = True

        # ──────────────────────────────────────────────
        # Cube task state
        # ──────────────────────────────────────────────
        # {
        #   "C1": {"obj": "obj_task1", "goal": 11, "marker": "goal_marker1"},
        #   "C2": {"obj": "obj_task2", "goal": 16, "marker": "goal_marker2"},
        # }
        self._cube_goals: dict[str, dict] = {}

        # ──────────────────────────────────────────────
        # ROS2 Action Servers
        # ──────────────────────────────────────────────
        self._pick_server = ActionServer(
            self,
            Pick,
            "pick",
            execute_callback=self.execute_pick,
            callback_group=self.callback_group,
        )

        self._place_server = ActionServer(
            self,
            Place,
            "place",
            execute_callback=self.execute_place,
            callback_group=self.callback_group,
        )

        self._reach_server = ActionServer(
            self,
            Reach,
            "reach",
            execute_callback=self.execute_reach,
            callback_group=self.callback_group,
        )

        self.get_logger().info("Action servers ready: /pick, /place, /reach")

        # ──────────────────────────────────────────────
        # State Publisher
        # ──────────────────────────────────────────────
        self._state_pub = self.create_publisher(
            String,
            "sim_state",
            10,
        )
        self._state_timer = self.create_timer(
            1.0,
            self._publish_state,
        )
        self.get_logger().info("State publisher ready on /sim_state (1Hz)")

        # ──────────────────────────────────────────────
        # TaskSpec Subscriber
        # ──────────────────────────────────────────────
        self.create_subscription(
            String,
            "task_spec",
            self._on_task_spec,
            10,
            callback_group=self.callback_group,
        )
        self.get_logger().info("Listening on /task_spec for cube spawn")

        # ──────────────────────────────────────────────
        # Simulation thread
        # ──────────────────────────────────────────────
        self._sim_thread = threading.Thread(
            target=self._run_simulation,
            daemon=True,
        )
        self._sim_thread.start()

    # ──────────────────────────────────────────────
    # Simulation loop
    # ──────────────────────────────────────────────
    def _run_simulation(self):
        """Run MuJoCo simulation in a separate thread."""
        self._viewer = mujoco.viewer.launch_passive(
            self.sim.model,
            self.sim.data,
        )

        while self._sim_running and self._viewer.is_running():
            with self._sim_lock:
                sim_time = self.sim.data.time

                # Update all robot motions
                for _, robot in self.sim.robots.items():
                    update_robot_motion(robot, sim_time)

                self.sim.update_held_objects()
                mujoco.mj_step(self.sim.model, self.sim.data)

                # 중요:
                # viewer.sync()도 mjData를 읽으므로 반드시 같은 lock 안에서 실행해야 함.
                self._viewer.sync()

            time.sleep(max(0, self.sim.model.opt.timestep - 0.0001))

        self._sim_running = False
    # ──────────────────────────────────────────────
    # Result helpers
    # ──────────────────────────────────────────────
    def _make_result(self, action_type, goal_handle, success, message):
        result = action_type.Result()
        result.success = bool(success)
        result.message = message

        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()

        return result

    def _normalize_angle(self, angle):
        return float(angle) % (2.0 * math.pi)

    def _angular_distance(self, a, b):
        diff = abs(self._normalize_angle(a) - self._normalize_angle(b))
        return min(diff, 2.0 * math.pi - diff)

    def _is_home_motion(self, joints):
        """
        HOME motion은 특정 zone을 향하는 motion이 아니다.

        기존 구조에서는 joints[0]만 보고 target_zone을 추정했기 때문에,
        HOME step도 임의의 adjacent zone을 향하는 것으로 오해될 수 있었다.

        Home 판정:
            J1~J5가 거의 0이면 HOME 자세로 본다.
            gripper 값은 open/closed 둘 다 허용한다.
        """
        if len(joints) != 6:
            return False

        eps = 1e-6

        return (
            abs(float(joints[0])) < eps
            and abs(float(joints[1])) < eps
            and abs(float(joints[2])) < eps
            and abs(float(joints[3])) < eps
            and abs(float(joints[4])) < eps
        )

    # ──────────────────────────────────────────────
    # Joint request validation / target inference
    # ──────────────────────────────────────────────
    def _validate_joint_request(self, robot_id, joints, duration):
        if robot_id not in self.sim.robots:
            return "FAIL_INVALID_ROBOT"

        if len(joints) != 6:
            return "FAIL_INVALID_JOINTS"

        if not all(math.isfinite(value) for value in joints):
            return "FAIL_INVALID_JOINTS"

        if not math.isfinite(duration) or duration <= 0.0:
            return "FAIL_INVALID_DURATION"

        robot = self.sim.robots[robot_id]
        ctrlrange = self.sim.model.actuator_ctrlrange
        ctrllimited = getattr(self.sim.model, "actuator_ctrllimited", None)

        for joint_index, value in enumerate(joints):
            actuator_index = robot.actuator_offset + joint_index
            lower, upper = ctrlrange[actuator_index]
            limited = True if ctrllimited is None else bool(ctrllimited[actuator_index])

            if limited and (value < lower or value > upper):
                self.get_logger().warn(
                    f"Robot {robot_id} joint[{joint_index}]={value:.6f} is outside "
                    f"ctrlrange [{lower:.6f}, {upper:.6f}]"
                )
                return "FAIL_CTRL_RANGE"

        return None

    def _infer_target_from_joint1(self, robot_id, joint1):
        """
        Joint1 angle을 보고 robot의 adjacent zone 중 어느 zone을 향하는지 추정.
        기존 bt_action_server가 zone_id를 joint sequence로 변환해서 보내므로,
        여기서는 joint1을 기반으로 target_zone을 복원한다.
        """
        robot = self.sim.robots[robot_id]
        measured = self._normalize_angle(joint1)

        candidates = []
        for cell_number, zone_id in enumerate(robot.adjacent_zones, start=1):
            ref_j1 = self._normalize_angle(robot.zone_direction_joint1(zone_id))
            candidates.append(
                {
                    "cell": cell_number,
                    "zone": zone_id,
                    "ref_j1": ref_j1,
                    "distance": self._angular_distance(measured, ref_j1),
                }
            )

        best = min(candidates, key=lambda item: item["distance"])
        return best

    # ──────────────────────────────────────────────
    # Motion start
    # ──────────────────────────────────────────────
    def _start_motion(
        self,
        robot_id,
        joints,
        duration,
        status_name,
        action_name,
        target_zone,
        on_complete,
    ):
        robot = self.sim.robots[robot_id]

        with self._sim_lock:
            if robot.status != "IDLE":
                return False, "FAIL_BUSY"

            robot.status = status_name
            robot.current_target_zone = target_zone
            robot._last_action_ok = True
            robot._last_action_msg = "SUCCESS"

            waypoints = [
                {
                    "name": f"{action_name} R{robot_id}",
                    "ctrl": joints,
                    "duration": duration,
                }
            ]

            start_waypoints(robot, waypoints, self.sim.data.time, on_complete)

        return True, "STARTED"

    # ──────────────────────────────────────────────
    # Generic joint action handler
    # ──────────────────────────────────────────────
    def input_joint(self, goal_handle, action_type, action_name, status_name):
        robot_id = goal_handle.request.robot_id
        joints = [float(v) for v in goal_handle.request.joints]
        duration = float(goal_handle.request.duration)

        validation_error = self._validate_joint_request(robot_id, joints, duration)
        if validation_error is not None:
            return self._make_result(
                action_type,
                goal_handle,
                False,
                validation_error,
            )

        is_home_motion = self._is_home_motion(joints)

        if is_home_motion:
            cell_number = 0
            target_zone = None
            ref_j1 = 0.0
            distance = 0.0

            self.get_logger().info(
                f"{action_name} request: Robot {robot_id} -> HOME motion, "
                f"joints={joints}, duration={duration:.3f}s"
            )

        else:
            infer = self._infer_target_from_joint1(robot_id, joints[0])
            cell_number = infer["cell"]
            target_zone = infer["zone"]
            ref_j1 = infer["ref_j1"]
            distance = infer["distance"]

            self.get_logger().info(
                f"{action_name} request: Robot {robot_id} -> "
                f"cell={cell_number}, zone={target_zone}, "
                f"measured_j1={self._normalize_angle(joints[0]):.3f}, "
                f"ref_j1={ref_j1:.3f}, dist={distance:.3f}, "
                f"joints={joints}, duration={duration:.3f}s"
            )
        robot = self.sim.robots[robot_id]

        # Pre-check for Place
        if action_name == "Place":
            if robot.holding_object is None:
                return self._make_result(
                    action_type,
                    goal_handle,
                    False,
                    "FAIL_NOT_HOLDING",
                )

            if target_zone in self.sim.zone_objects:
                return self._make_result(
                    action_type,
                    goal_handle,
                    False,
                    "FAIL_TARGET_ZONE_OCCUPIED",
                )

        def on_complete():
            post_ok = True
            post_msg = "SUCCESS"

            if action_name == "Pick":
                if robot.holding_object is not None:
                    post_ok = False
                    post_msg = "FAIL_ALREADY_HOLDING"
                else:
                    conflict = self.sim.check_collision(robot_id, target_zone)

                    if conflict is not None:
                        post_ok = False
                        post_msg = "FAIL_COLLISION"
                    else:
                        obj_name = self.sim.zone_objects.get(target_zone)

                        if obj_name is None:
                            post_ok = False
                            post_msg = "FAIL_NO_OBJECT"
                        else:
                            self.sim.attach_object(robot_id, obj_name)
                            self.get_logger().info(
                                f"Pick attach: Robot {robot_id} attached '{obj_name}' "
                                f"from cell {cell_number} / zone {target_zone}"
                            )

            elif action_name == "Place":
                if robot.holding_object is None:
                    post_ok = False
                    post_msg = "FAIL_NOT_HOLDING"
                elif target_zone in self.sim.zone_objects:
                    post_ok = False
                    post_msg = "FAIL_TARGET_ZONE_OCCUPIED"
                else:
                    conflict = self.sim.check_collision(robot_id, target_zone)

                    if conflict is not None:
                        post_ok = False
                        post_msg = "FAIL_COLLISION"
                    else:
                        ok = self.sim.detach_object(robot_id, target_zone)

                        if not ok:
                            post_ok = False
                            post_msg = "FAIL_DETACH"
                        else:
                            self.get_logger().info(
                                f"Place detach: Robot {robot_id} detached to "
                                f"cell {cell_number} / zone {target_zone}"
                            )

            # Reach는 별도 post 작업 없음
            robot._last_action_ok = post_ok
            robot._last_action_msg = post_msg
            robot.status = "IDLE"
            robot.current_target_zone = None

        started, message = self._start_motion(
            robot_id=robot_id,
            joints=joints,
            duration=duration,
            status_name=status_name,
            action_name=action_name,
            target_zone=target_zone,
            on_complete=on_complete,
        )

        if not started:
            return self._make_result(
                action_type,
                goal_handle,
                False,
                message,
            )

        while robot.status != "IDLE":
            feedback = action_type.Feedback()

            if target_zone is None:
                feedback.status = f"{robot.status}:HOME"
            else:
                feedback.status = f"{robot.status}:cell={cell_number}:zone={target_zone}"

            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

        post_ok = getattr(robot, "_last_action_ok", True)
        post_msg = getattr(robot, "_last_action_msg", "SUCCESS")

        if target_zone is None:
            self.get_logger().info(
                f"{action_name} result: Robot {robot_id} -> HOME, {post_msg}"
            )
        else:
            self.get_logger().info(
                f"{action_name} result: Robot {robot_id} -> "
                f"cell={cell_number}, zone={target_zone}, {post_msg}"
            )
        return self._make_result(
            action_type,
            goal_handle,
            post_ok,
            post_msg,
        )

    # ──────────────────────────────────────────────
    # Action callbacks
    # ──────────────────────────────────────────────
    def execute_pick(self, goal_handle):
        """Execute Pick action with direct joints + attach."""
        return self.input_joint(goal_handle, Pick, "Pick", "PICKING")

    def execute_place(self, goal_handle):
        """Execute Place action with direct joints + detach."""
        return self.input_joint(goal_handle, Place, "Place", "PLACING")

    def execute_reach(self, goal_handle):
        """Execute Reach action with direct joints only."""
        return self.input_joint(goal_handle, Reach, "Reach", "REACHING")

    # ──────────────────────────────────────────────
    # /task_spec subscriber
    # ──────────────────────────────────────────────
    def _on_task_spec(self, msg: String):
        """
        /task_spec 토픽 수신.

        Expected format:
        {
          "cubes": {
            "C1": {"from_zone": 4, "to_zone": 11},
            "C2": {"from_zone": 5, "to_zone": 16}
          }
        }

        동작:
        - 기존 spawned cube를 숨김
        - obj_taskN을 from_zone으로 spawn
        - goal_markerN을 to_zone에 표시
        - cube_id ↔ obj_taskN ↔ goal 정보 저장
        """
        try:
            task_spec = json.loads(msg.data)
            cubes = task_spec.get("cubes", {})
        except Exception as e:
            self.get_logger().error(f"/task_spec 파싱 오류: {e}")
            return

        if not cubes:
            self.get_logger().warn("/task_spec 수신했지만 cubes가 비어있음")
            return

        self.get_logger().info(f"[TASK_SPEC] received: {task_spec}")


        with self._sim_lock:
            # 기존 cube reset
            for cube_id, info in list(self._cube_goals.items()):
                obj_name = info.get("obj")
                if obj_name:
                    self.sim.hide_object(obj_name)

            # 기존 goal zone 색 복원
            self.sim.reset_goal_marked_zones()

            self._cube_goals.clear()

            # 새 task cube spawn
            max_task_objects = 16

            for marker_id, (cube_id, pos) in enumerate(cubes.items(), start=1):
                if marker_id > max_task_objects:
                    self.get_logger().warn(
                        f"오브젝트 부족: {cube_id} 스킵. 현재 hidden object pool은 최대 {max_task_objects}개"
                    )
                    continue

                try:
                    from_zone = int(pos["from_zone"])
                    to_zone = int(pos["to_zone"])
                except Exception as e:
                    self.get_logger().warn(f"{cube_id} zone 파싱 실패: {e}")
                    continue

                try:
                    cube_num = int(str(cube_id).replace("C", ""))
                except Exception:
                    cube_num = marker_id

                if cube_num < 1 or cube_num > max_task_objects:
                    self.get_logger().warn(
                        f"오브젝트 부족: {cube_id} 스킵. 현재 hidden object pool은 최대 {max_task_objects}개"
                    )
                    continue

                obj_name = f"obj_task{cube_num}"
                marker_id_for_cube = cube_num

                ok = self.sim.spawn_named_object_at_zone(obj_name, from_zone)

                if not ok:
                    self.get_logger().error(
                        f"[SPAWN FAIL] {cube_id}: {obj_name} zone {from_zone}"
                    )
                    continue

                marker_name = self.sim.spawn_goal_marker_at_zone(
                    marker_id_for_cube,
                    to_zone,
                )
                self._cube_goals[cube_id] = {
                    "obj": obj_name,
                    "goal": to_zone,
                    "marker": marker_name,
                }

                self.get_logger().info(
                    f"[SPAWN] {cube_id} ({obj_name}) → zone {from_zone}, goal {to_zone}"
                )

            mujoco.mj_forward(self.sim.model, self.sim.data)

        # spawn 직후 바로 state publish
        self._publish_state()

    # ──────────────────────────────────────────────
    # /sim_state publisher
    # ──────────────────────────────────────────────
    def _publish_state(self):
        """Publish simulation state as JSON on /sim_state topic."""
        with self._sim_lock:
            state = self.sim.get_state()

            # zone_objects 역방향 매핑: obj_name -> zone_id
            obj_to_zone = {
                obj_name: zone_id
                for zone_id, obj_name in state["zone_objects"].items()
            }

            cube_states = {}

            for cube_id, info in self._cube_goals.items():
                obj_name = info["obj"]
                goal = int(info["goal"])

                current = obj_to_zone.get(obj_name)

                if current is None:
                    # 로봇이 들고 있는 중이면 holding에서 찾기
                    for rid, rstate in state["robot_states"].items():
                        if rstate["holding"] == obj_name:
                            # 들고 있는 동안은 정확한 zone이 애매하므로 target_zone 사용
                            current = rstate.get("target_zone", -1)
                            break

                if current is not None:
                    cube_states[cube_id] = {
                        "current": int(current),
                        "goal": goal,
                    }

            msg_data = {
                "cube_states": cube_states,
                "zone_objects": {
                    str(k): v
                    for k, v in state["zone_objects"].items()
                },
                "robot_states": {},
            }

            for rid, rstate in state["robot_states"].items():
                msg_data["robot_states"][str(rid)] = {
                    "holding": rstate["holding"],
                    "adjacent_zones": rstate["adjacent_zones"],
                    "status": rstate["status"],
                    "target_zone": rstate["target_zone"],
                }

        msg = String()
        msg.data = json.dumps(msg_data)
        self._state_pub.publish(msg)

    # ──────────────────────────────────────────────
    # Shutdown
    # ──────────────────────────────────────────────
    def destroy_node(self):
        self._sim_running = False
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimActionServer()

    num_threads = int(os.getenv("SIM_EXECUTOR_THREADS", "64"))
    executor = MultiThreadedExecutor(num_threads=num_threads)
    executor.add_node(node)

    node.get_logger().info(f"Executor threads: {num_threads}")

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()