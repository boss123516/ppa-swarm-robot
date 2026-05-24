import json
from std_msgs.msg import String
from modules.utils import config, optional_import
env_pkg = config.get('scenario').get('environment')
bt_module = optional_import(env_pkg + ".bt_nodes")

from modules.bt_constructor import build_behavior_tree
from modules.ros_bridge import ROSBridge

STATE_TOPIC = "/state_publisher"

class Agent:
    def __init__(self, ros_namespace=None):
        self.blackboard = {"assignments": {}}
        self.ros_bridge = ROSBridge.get()
        self.ros_namespace = ros_namespace

        # grid_state 자동 구독 — blackboard에 항상 최신 상태 유지
        self.ros_bridge.node.create_subscription(
            String, STATE_TOPIC, self._on_state_update, 10
        )

    def _on_state_update(self, msg):
        try:
            state = json.loads(msg.data)
            self.blackboard["grid_state"] = state
        except Exception:
            pass

    def create_behavior_tree(self, behavior_tree_xml):
        self.behavior_tree_xml = behavior_tree_xml
        self.tree = build_behavior_tree(self, behavior_tree_xml, env_pkg)

    def _reset_bt_action_node_status(self):
        self.tree.reset()

    async def run_tree(self):
        self._reset_bt_action_node_status()
        return await self.tree.run(self, self.blackboard)

