import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from omx_task_bridge.ollama_client import query_ollama
from omx_task_bridge.task_schema import parse_task_json


class NLParserNode(Node):
    def __init__(self):
        super().__init__('nl_parser_node')
        self.publisher_ = self.create_publisher(String, '/task_spec', 10)
        self.get_logger().info(
            "NL Parser ready.\n"
            "입력 예시: C1 2 to 11, C2 4 to 11, C3 9 to 16\n"
            "Publishing to /task_spec"
        )

    def process_command(self, user_command: str) -> None:
        user_command = user_command.strip()
        if not user_command:
            return

        self.get_logger().info(f'[INPUT] {user_command}')

        try:
            raw_output = query_ollama(user_command)
            self.get_logger().info(f'[LLM RAW] {raw_output}')

            task_dict = parse_task_json(raw_output)
            task_json = json.dumps(task_dict, ensure_ascii=False)

            msg = String()
            msg.data = task_json
            self.publisher_.publish(msg)

            self.get_logger().info(f'[PUBLISHED] /task_spec → {task_json}')

        except Exception as e:
            self.get_logger().error(f'파싱 실패: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = NLParserNode()

    try:
        while rclpy.ok():
            user_command = input('\nNL 명령 입력 > ').strip()
            if user_command.lower() in ('exit', 'quit'):
                break
            node.process_command(user_command)
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()