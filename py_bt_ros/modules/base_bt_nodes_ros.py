import os
import time

from modules.base_bt_nodes import Node, Status
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus


class ConditionWithROSTopics(Node):
    def __init__(self, name, agent, msg_types_topics):
        super().__init__(name)
        self.ros = agent.ros_bridge
        self._cache = {}
        for msg_type, topic, key in msg_types_topics:
            self.ros.node.create_subscription(
                msg_type, topic,
                lambda m, k=key: self._cache.__setitem__(k, m),
                1
            )
        # For PA-BT
        self.is_expanded = False
        self.type = "Condition"

    async def run(self, agent, blackboard):
        if not self._cache:
            self.status = Status.RUNNING
        elif self._predicate(agent, blackboard):
            self.status = Status.SUCCESS
        else:
            self.status = Status.FAILURE
        
        # For PA-BT
        blackboard[self.name] = {'status': self.status, 'is_expanded': self.is_expanded} 

        return self.status

    def _predicate(self, agent, blackboard) -> bool: # 내 조건이 만족했는가?"를 판단하는 코드 구현
        raise NotImplementedError

    def set_expanded(self): # For PA-BT
        self.is_expanded = True


class ActionWithROSAction(Node):
    """
    심플 ROS Action 클라이언트 베이스.
      - action_spec: (ActionType, action_name)
      - _build_goal(): Goal 생성
      - _interpret_result(): 완료 시 SUCCESS/FAILURE 매핑

    추가 기능:
      - 'sending'/'running' 단계에서 타임아웃이 지나면 'idle'로 복귀하여 재시도.
        고부하 상황(36 robot 동시 dispatch)에서 callback 누락으로 인한 무한 RUNNING 방지.
    """

    # 클래스 레벨 기본값 (필요시 환경변수로 조정)
    SEND_TIMEOUT_SEC = float(os.environ.get("BT_ACTION_SEND_TIMEOUT", "8.0"))
    RUN_TIMEOUT_SEC = float(os.environ.get("BT_ACTION_RUN_TIMEOUT", "60.0"))
    MAX_RETRIES = int(os.environ.get("BT_ACTION_MAX_RETRIES", "3"))

    def __init__(self, name, agent, action_spec):
        super().__init__(name)
        self.ros = agent.ros_bridge
        action_type, action_name = action_spec
        self.client = ActionClient(self.ros.node, action_type, action_name)

        self._goal_handle = None
        self._result_future = None
        self._phase = 'idle'                # 'idle' -> 'sending' -> 'running'
        self._phase_started_at = 0.0        # time.monotonic() 기준
        self._retry_count = 0

        # For PA-BT
        self.type = "Action"

    def _build_goal(self, agent, blackboard):
        raise NotImplementedError

    def _on_running(self, agent, blackboard):
        pass

    def _interpret_result(self, result, agent, blackboard, status_code=None):
        if status_code == GoalStatus.STATUS_SUCCEEDED:
            return Status.SUCCESS
        return Status.FAILURE

    def _reset_phase(self):
        self._phase = 'idle'
        self._goal_handle = None
        self._result_future = None
        self._phase_started_at = 0.0

    async def run(self, agent, blackboard):
        import time
        now = time.monotonic()

        # ─────────────────────────────────────────────
        # IDLE: 처음 진입 또는 재시도 대기
        # ─────────────────────────────────────────────
        if self._phase == 'idle':
            if not self.client.wait_for_server(timeout_sec=0.0):
                self.status = Status.RUNNING
                return self.status

            goal = self._build_goal(agent, blackboard)
            if goal is None:
                self.status = Status.FAILURE
                return self.status

            self.client.send_goal_async(goal).add_done_callback(self._on_goal_response)
            self._phase = 'sending'
            self._phase_started_at = now
            self.status = Status.RUNNING
            return self.status

        # ─────────────────────────────────────────────
        # SENDING: goal accept 응답 대기 + 타임아웃
        # ─────────────────────────────────────────────
        if self._phase == 'sending':
            elapsed = now - self._phase_started_at

            if elapsed > self.SEND_TIMEOUT_SEC:
                self._retry_count += 1
                print(
                    f"[{self.name}] send-phase timeout after {elapsed:.1f}s, "
                    f"retry {self._retry_count}/{self.MAX_RETRIES}"
                )

                if self._retry_count > self.MAX_RETRIES:
                    print(f"[{self.name}] giving up after {self.MAX_RETRIES} retries")
                    self._reset_phase()
                    self._retry_count = 0
                    self.status = Status.FAILURE
                    return self.status

                # idle로 복귀하여 다음 tick에 재전송
                self._reset_phase()

            self.status = Status.RUNNING
            return self.status

        # ─────────────────────────────────────────────
        # RUNNING: result 대기 + 타임아웃
        # ─────────────────────────────────────────────
        if self._phase == 'running':
            elapsed = now - self._phase_started_at

            if self._result_future and self._result_future.done():
                try:
                    res = self._result_future.result()
                    self.status = self._interpret_result(
                        res.result, agent, blackboard, res.status
                    )
                except Exception:
                    self.status = Status.FAILURE

                self._reset_phase()
                self._retry_count = 0
                return self.status

            if not self.client.wait_for_server(timeout_sec=0.0):
                print(f"[{self.name}] action server gone during run")
                self._reset_phase()
                self.status = Status.FAILURE
                return self.status

            if elapsed > self.RUN_TIMEOUT_SEC:
                print(
                    f"[{self.name}] run-phase timeout after {elapsed:.1f}s, "
                    f"giving up (no retry on running phase)"
                )
                # running 단계에서 멈추면 sim 쪽에 이미 명령이 진행 중일 수 있어
                # 재시도하지 말고 FAILURE로 종료. allocation에서 다시 잡힘.
                self._reset_phase()
                self._retry_count = 0
                self.status = Status.FAILURE
                return self.status

            self.status = self._on_running(agent, blackboard)
            return self.status

        self.status = Status.RUNNING
        return self.status

    def _on_goal_response(self, future):
        try:
            self._goal_handle = future.result()
        except Exception:
            self._reset_phase()
            return

        if not self._goal_handle.accepted:
            self._reset_phase()
            return

        self._result_future = self._goal_handle.get_result_async()
        self._phase = 'running'
        # running 단계 진입 시점 갱신 — sending에 머문 시간은 timeout에서 빼줌
        import time
        self._phase_started_at = time.monotonic()

class ActionWithROSService(Node):
    """
    심플 ROS Service 클라이언트 베이스.
      - service_spec: (SrvType, service_name)
      - _build_request(): 서비스 요청 메시지 생성
      - _interpret_response(): 응답을 SUCCESS/FAILURE로 매핑
    """
    def __init__(self, name, agent, service_spec):
        super().__init__(name)
        self.ros = agent.ros_bridge
        srv_type, srv_name = service_spec
        self.client = self.ros.node.create_client(srv_type, srv_name)

        self._future = None
        self._sent = False

        # For PA-BT
        self.type = "Action"

    def _build_request(self, agent, blackboard):
        # 하위 클래스에서 구현
        raise NotImplementedError

    def _interpret_response(self, response, agent, blackboard):
        # 기본 매핑: 서비스 호출 성공 자체를 SUCCESS로 간주
        # 필요 시 하위 클래스에서 오버라이드
        return Status.SUCCESS

    async def run(self, agent, blackboard):
        # 서비스가 아직 준비 안 되었으면 다음 틱에 재시도
        if not self.client.wait_for_service(timeout_sec=0.0):
            self.status = Status.RUNNING
            return self.status

        # 최초 1회 호출
        if not self._sent:
            req = self._build_request(agent, blackboard)
            if req is None:
                self.status = Status.FAILURE
                return self.status
            self._future = self.client.call_async(req)
            self._sent = True
            self.status = Status.RUNNING
            return self.status

        # 응답 도착 확인
        if self._future and self._future.done():
            resp = self._future.result()
            self.status = self._interpret_response(resp, agent, blackboard)
            self._sent = False
            return self.status

        # 아직 응답 대기 중
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        # 서비스는 취소 개념이 없으므로 플래그만 초기화
        self._sent = False


class ActionWithROSTopic(Node):
    """
    심플 ROS Topic 퍼블리셔 베이스.
      - topic_spec: (MsgType, topic_name)
      - _build_message(): 퍼블리시할 메시지 생성 (None 반환 시 FAILURE)
      - _interpret_publish(): 퍼블리시 결과를 SUCCESS/FAILURE로 매핑
    """
    def __init__(self, name, agent, topic_spec):
        super().__init__(name)
        self.ros = agent.ros_bridge
        msg_type, topic_name = topic_spec
        self._pub = self.ros.node.create_publisher(msg_type, topic_name, 10)

        # For PA-BT
        self.type = "Action"

    def _build_message(self, agent, blackboard):
        # 하위 클래스에서 구현
        # 퍼블리시할 메시지를 반환; None이면 FAILURE
        raise NotImplementedError

    def _interpret_publish(self, msg, agent, blackboard):
        # 기본 매핑: 퍼블리시 성공 자체를 SUCCESS로 간주
        # 필요 시 하위 클래스에서 오버라이드
        return Status.SUCCESS

    async def run(self, agent, blackboard):
        msg = self._build_message(agent, blackboard)
        if msg is None:
            self.status = Status.FAILURE
            return self.status

        self._pub.publish(msg)
        self.status = self._interpret_publish(msg, agent, blackboard)
        return self.status

    def halt(self):
        pass  # 토픽 퍼블리시는 취소 개념이 없음
