from launch import LaunchDescription
from launch.actions import ExecuteProcess


PY_BT_ROS_DIR = "/home/boss/swarm-robot-bt/py_bt_ros"
SWARM_CONFIG = "scenarios/swarm_robot/configs/config_swarm_robot.yaml"


def generate_launch_description():
    processes = []

    for i in range(1, 10):
        processes.append(
            ExecuteProcess(
                cmd=[
                    "python3",
                    "main.py",
                    "--config",
                    SWARM_CONFIG,
                    "--ns",
                    f"/robot_{i}",
                ],
                cwd=PY_BT_ROS_DIR,
                output="screen",
            )
        )

    return LaunchDescription(processes)