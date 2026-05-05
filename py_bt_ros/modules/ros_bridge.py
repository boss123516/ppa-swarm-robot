# ros_bridge.py
import os
import threading
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node as RclNode


class ROSBridge:
    """
    단일 ROS 노드와 executor를 관리하는 싱글톤.
    모든 BT 노드들이 bridge.node를 통해 ROS와 통신한다.

    Note:
        16~36 robot 규모에서 한 노드에 sub이 많아지므로
        SingleThreadedExecutor 대신 MultiThreadedExecutor를 사용한다.
        단, ReentrantCallbackGroup으로 sub을 만들지 않으면 어차피
        callback은 직렬화되니, callback group 지정도 필요하다.
    """

    _instance = None

    def __init__(self, node_name='space_bt_bridge', namespace=''):
        if ROSBridge._instance is not None:
            raise RuntimeError("ROSBridge is a singleton. Use ROSBridge.get().")

        # rclpy 초기화
        rclpy.init(args=None)

        # node 생성
        self.node = RclNode(node_name=node_name, namespace=namespace)

        # executor 스레드 수: 환경변수로 조정 가능, 기본 4
        num_threads = int(os.getenv("ROS_EXECUTOR_THREADS", "4"))

        self.executor = MultiThreadedExecutor(num_threads=num_threads)
        self.executor.add_node(self.node)

        print(
            f"[ROSBridge] MultiThreadedExecutor started "
            f"(num_threads={num_threads})"
        )

        # spin을 백그라운드에서 돌리는 스레드
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        ROSBridge._instance = self

    def _spin(self):
        try:
            self.executor.spin()
        except Exception as e:
            print(f"[ROSBridge] Spin thread stopped: {e}")

    @classmethod
    def get(cls, node_name='space_bt_bridge', namespace=''):
        if cls._instance is None:
            cls._instance = ROSBridge(node_name=node_name, namespace=namespace)
        return cls._instance

    def shutdown(self):
        """Stop executor thread and shutdown rclpy cleanly."""
        try:
            self.executor.shutdown()
        except Exception:
            pass
        try:
            self.node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        ROSBridge._instance = None

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.shutdown()