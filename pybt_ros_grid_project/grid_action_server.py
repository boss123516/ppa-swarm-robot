from __future__ import annotations

import argparse
import json
import threading
import time
from pathlib import Path

import pygame
import yaml

try:
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from robot_grid_interfaces.action import Reach as ReachAction, Pick as PickAction, Place as PlaceAction
except Exception as exc:  # pragma: no cover
    rclpy = None
    ActionServer = CancelResponse = GoalResponse = ReentrantCallbackGroup = MultiThreadedExecutor = Node = String = None
    ReachAction = PickAction = PlaceAction = None
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None

from scenarios.robot_grid.world import GridWorld, CommandState


def load_config(config_path: str) -> dict:
    with open(config_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class GridActionServer(Node):
    def __init__(
        self,
        asset_path: Path,
        state_topic: str = "/state_publisher",
        box_topic: str = "/box_states",
        grid_size: int = 3,
    ):
        super().__init__("grid_action_server")
        self._lock = threading.RLock()
        self._running = True
        self._last_state_payload = ""
        self._last_state_pub_time = 0.0
        self._cb_group = ReentrantCallbackGroup()

        pygame.init()
        pygame.display.set_caption("Pygame Robot Grid ROS Action Server")

        self.world = GridWorld(asset_path, grid_size=grid_size)
        self.screen = pygame.display.set_mode(self.world.window_size)
        self.clock = pygame.time.Clock()

        self.state_topic = state_topic
        self.box_topic = box_topic
        self.state_pub = self.create_publisher(String, state_topic, 10)
        self.box_pub = self.create_publisher(String, box_topic, 10)

        self.reach_server = ActionServer(
            self,
            ReachAction,
            "/reach",
            execute_callback=self._execute_reach,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.pick_server = ActionServer(
            self,
            PickAction,
            "/pick",
            execute_callback=self._execute_pick,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.place_server = ActionServer(
            self,
            PlaceAction,
            "/place",
            execute_callback=self._execute_place,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"GridActionServer ready: /reach, /pick, /place, /state_publisher, /box_states, grid_size={grid_size}"
        )

    def _goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def publish_state(self, force: bool = False):
        snapshot = self.world.state_snapshot()
        payload = json.dumps(snapshot, ensure_ascii=False, sort_keys=True)
        now = time.monotonic()
        if not force and payload == self._last_state_payload and (now - self._last_state_pub_time) < 0.2:
            return
        msg = String()
        msg.data = payload
        self.state_pub.publish(msg)
        self.box_pub.publish(msg)
        self._last_state_payload = payload
        self._last_state_pub_time = now

    def run_pygame_loop(self):
        self.publish_state(force=True)
        while self._running and rclpy.ok():
            dt = self.clock.tick(60) / 1000.0
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self._running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    self._running = False

            with self._lock:
                self.world.update(dt)
                self.world.draw(self.screen)
                self.publish_state(force=False)

            pygame.display.flip()

        self._running = False

    def shutdown(self):
        self._running = False
        with self._lock:
            self.publish_state(force=True)
        try:
            self.reach_server.destroy()
            self.pick_server.destroy()
            self.place_server.destroy()
        except Exception:
            pass
        pygame.quit()

    def _queue_or_abort(self, queue_fn, *args):
        with self._lock:
            command_id = queue_fn(*args)
            if command_id is None:
                return None, self.world.last_error
            self.publish_state(force=True)
            return command_id, ""

    def _wait_for_command(self, goal_handle, command_id: int, robot_id: str, feedback_msg, result_msg):
        while rclpy.ok() and self._running:
            if goal_handle.is_cancel_requested:
                with self._lock:
                    self.world.cancel_robot_goal(robot_id)
                    self.publish_state(force=True)
                goal_handle.canceled()
                result_msg.success = False
                if hasattr(result_msg, "message"):
                    result_msg.message = "Goal cancelled"
                return result_msg

            with self._lock:
                status = self.world.command_status(command_id)
                progress = self.world.command_progress(command_id)
                self.publish_state(force=False)

            if hasattr(feedback_msg, "progress"):
                feedback_msg.progress = float(progress)
            goal_handle.publish_feedback(feedback_msg)

            if status == CommandState.SUCCESS:
                goal_handle.succeed()
                result_msg.success = True
                return result_msg

            if status == CommandState.FAILURE:
                goal_handle.abort()
                result_msg.success = False
                if hasattr(result_msg, "message"):
                    result_msg.message = "Command failed"
                return result_msg

            time.sleep(0.05)

        goal_handle.abort()
        result_msg.success = False
        if hasattr(result_msg, "message"):
            result_msg.message = "Server stopped"
        return result_msg

    def _execute_reach(self, goal_handle):
        goal = goal_handle.request
        command_id, error = self._queue_or_abort(self.world.queue_reach, goal.robot_id, goal.cell_id)

        result = ReachAction.Result()
        result.success = False
        result.message = ""

        if command_id is None:
            goal_handle.abort()
            result.message = error
            return result

        feedback = ReachAction.Feedback()
        feedback.phase = "reaching"
        feedback.robot_id = goal.robot_id
        feedback.cell_id = goal.cell_id
        feedback.progress = 0.0

        result = self._wait_for_command(goal_handle, command_id, goal.robot_id, feedback, result)
        result.message = f"{goal.robot_id} reached {goal.cell_id}" if result.success else result.message
        return result

    def _execute_pick(self, goal_handle):
        goal = goal_handle.request
        command_id, error = self._queue_or_abort(self.world.queue_pick, goal.robot_id)

        result = PickAction.Result()
        result.success = False
        result.item_id = ""
        result.message = ""

        if command_id is None:
            goal_handle.abort()
            result.message = error
            return result

        feedback = PickAction.Feedback()
        feedback.phase = "picking"
        feedback.robot_id = goal.robot_id
        feedback.item_id = ""
        feedback.progress = 0.0

        result = self._wait_for_command(goal_handle, command_id, goal.robot_id, feedback, result)

        with self._lock:
            robot = self.world.robots[self.world.parse_robot_id(goal.robot_id)]
            item_id = robot.holding_item_id or ""

        result.item_id = item_id
        result.message = f"{goal.robot_id} picked {item_id}" if result.success else result.message
        return result

    def _execute_place(self, goal_handle):
        goal = goal_handle.request

        with self._lock:
            robot = self.world.robots.get(self.world.parse_robot_id(goal.robot_id))
            item_id_before = robot.holding_item_id if robot else ""
            target_cell = self.world.cell_label(robot.last_cell) if robot and robot.last_cell is not None else ""

        command_id, error = self._queue_or_abort(self.world.queue_place, goal.robot_id)

        result = PlaceAction.Result()
        result.success = False
        result.item_id = item_id_before or ""
        result.cell_id = target_cell
        result.message = ""

        if command_id is None:
            goal_handle.abort()
            result.message = error
            return result

        feedback = PlaceAction.Feedback()
        feedback.phase = "placing"
        feedback.robot_id = goal.robot_id
        feedback.item_id = item_id_before or ""
        feedback.cell_id = target_cell
        feedback.progress = 0.0

        result = self._wait_for_command(goal_handle, command_id, goal.robot_id, feedback, result)
        result.message = f"{goal.robot_id} placed {result.item_id} at {result.cell_id}" if result.success else result.message
        return result


def main():
    if rclpy is None or ReachAction is None:
        raise RuntimeError(
            "ROS 2 or robot_grid_interfaces is not available. Build ros2_ws/src/robot_grid_interfaces and source the workspace first."
        ) from _IMPORT_ERROR

    parser = argparse.ArgumentParser(description="Pygame robot-grid action server")
    parser.add_argument("--config", default="config_robot_grid.yaml", help="Path to YAML config")
    parser.add_argument("--state-topic", default="/state_publisher")
    parser.add_argument("--box-topic", default="/box_states")
    parser.add_argument("--grid-size", type=int, default=None, help="Optional grid size override")
    args = parser.parse_args()

    config = load_config(args.config)
    grid_size = args.grid_size if args.grid_size is not None else int(config.get("scenario", {}).get("grid_size", 3))

    asset_path = Path(__file__).resolve().parent / "scenarios" / "robot_grid" / "assets" / "robot_arm.png"

    rclpy.init(args=None)
    node = GridActionServer(
        asset_path,
        state_topic=args.state_topic,
        box_topic=args.box_topic,
        grid_size=grid_size,
    )

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.run_pygame_loop()
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
