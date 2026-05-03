import asyncio
import argparse
import cProfile

from modules.utils import set_config


parser = argparse.ArgumentParser(description="py_bt_ros synchronized swarm runner")
parser.add_argument(
    "--config",
    type=str,
    default="scenarios/swarm_robot/configs/config_swarm_robot.yaml",
    help="Path to the configuration file",
)
args = parser.parse_args()

set_config(args.config)

from modules.utils import config
from modules.swarm_bt_runner import SwarmBTRunner


bt_runner = SwarmBTRunner(config)


if __name__ == "__main__":
    if config["bt_runner"]["profiling_mode"]:
        cProfile.run("asyncio.run(bt_runner.loop())", sort="cumulative")
    else:
        try:
            asyncio.run(bt_runner.loop())
        except KeyboardInterrupt:
            bt_runner.close()