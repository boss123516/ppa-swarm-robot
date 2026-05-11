import argparse
import asyncio
import os
import yaml

import modules.utils as utils


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    args = parser.parse_args()

    with open(args.config, "r") as f:
        config = yaml.safe_load(f)

    # IMPORTANT:
    # base_bt_nodes.py reads modules.utils.config at import time.
    utils.config = config

    swarm_cfg = config.get("swarm", {})
    grid_size = swarm_cfg.get("grid_size", None)

    if grid_size is not None:
        os.environ["OMX_GRID_SIZE"] = str(grid_size)
        os.environ["GRID_SIZE"] = str(grid_size)
        print(f"[main_swarm] set GRID_SIZE from config: {grid_size}")

    # IMPORTANT:
    # Import after utils.config and GRID_SIZE env are set.
    env_pkg = config.get("scenario", {}).get("environment", "")
    runner_mode = config.get("bt_runner", {}).get("mode", "")

    if env_pkg.endswith("swarm_robot_ppa") or runner_mode == "ppa_tree_tick":
        from modules.ppa_swarm_bt_runner import PPASwarmBTRunner

        bt_runner = PPASwarmBTRunner(config)
    else:
        from modules.swarm_bt_runner import SwarmBTRunner

        bt_runner = SwarmBTRunner(config)

    asyncio.run(bt_runner.loop())


if __name__ == "__main__":
    main()
