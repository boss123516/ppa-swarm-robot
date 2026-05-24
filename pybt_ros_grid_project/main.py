import asyncio
import argparse
import cProfile

from modules.utils import set_config

# Parse command line arguments
parser = argparse.ArgumentParser(description='py_bt_ros')
parser.add_argument('--config', type=str, default='config_robot_grid.yaml', help='Path to the configuration file (default: --config=config.yaml)')
parser.add_argument('--command', type=str, default=None, help='User command for LLM-based BT generation')
args = parser.parse_args()

# Load configuration and initialize the environment
set_config(args.config)
from modules.utils import config
from modules.bt_runner import BTRunner
bt_runner = BTRunner(config, user_command=args.command)


async def loop():
    while bt_runner.running:
        bt_runner.handle_keyboard_events()
        if not bt_runner.paused:
            await bt_runner.step()
        bt_runner.render()

    bt_runner.close()



if __name__ == "__main__":
    try:
        if config.get('bt_runner', {}).get('profiling_mode', False):
            cProfile.run('main()', sort='cumulative')
        else:
            asyncio.run(loop())
    finally:
        try:
            from ppa_planner.ppa_bt_constructor import llm_provider
            llm_provider.print_stats()
        except Exception as e:
            print(f"[Stats] Could not print LLM stats: {e}")