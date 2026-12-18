# A3에서 로봇 1·2의 작업 결과를 
# D4에서 검사하고 기록할 수 있도록 전달 및 연결 하는 파일





import time


def to_d4_status(message):
    """ROS RobotTaskStatus를 D4 계약 검증기가 읽는 사전으로 변환한다."""
    # 받은 데이터를 D4에서 읽을 수 있는 형태로 바꾼다.
    from rosidl_runtime_py.convert import message_to_ordereddict

    return message_to_ordereddict(message)


def _received_boottime_s():
    """수신 시각을 ROS sim time과 분리된 CLOCK_BOOTTIME 초로 반환한다."""
    # 데이터를 받은 시각을 초 단위로 확인한다.
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def run(on_status):
    """A3 상태 Topic을 구독하고 검증 callback에 상태와 수신 시각을 전달한다."""
    # 로봇 1·2의 작업 결과를 받기 위해 필요한 기능을 불러옴.
    import rclpy
    from ax_interfaces.msg import RobotTaskStatus
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

    class D4Input(Node):
        """A3 상태 Topic을 D4 검증 callback에 연결하는 내부 ROS 노드."""

        def __init__(self):
            """로봇별 RobotTaskStatus subscription을 만들고 D4 입력 노드를 준비한다."""
            super().__init__(
                "d4_a3_status_input",
                parameter_overrides=[Parameter("use_sim_time", value=True)],
            )
            # 데이터를 받을 때 사용할 설정
            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                # 늦게 시작한 D4도 A3의 최신 상태를 받도록 A3 RobotTaskStatus QoS와 맞춘다.
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            # Node 내부 목록과 분리해 보관하여 destroy_node()가 구독을 안전하게 정리하게 한다.
            self._status_subscriptions = []
            # 두 로봇의 결과를 각각 받음.
            robot_ids = self.declare_parameter("robot_ids", ["robot_1", "robot_2"]).value
            for robot_id in robot_ids:
                topic = f"/ax/{robot_id}/executor/status"
                subscription = self.create_subscription(
                    RobotTaskStatus,
                    topic,
                    lambda message, expected=robot_id: self.receive(message, expected),
                    qos,
                )
                self._status_subscriptions.append(subscription)
                self.get_logger().info(f"A3 상태 수신 대기: {topic}")

        def receive(self, message, expected_robot_id):
            """수신 로봇 ID를 확인한 뒤 D4 상태 callback에 검증 입력을 전달한다."""
            # 데이터를 받은 시각과 내용을 확인함.
            received_boottime_s = _received_boottime_s()
            status = to_d4_status(message)
            # 로봇 번호가 다르면 잘못 받은 데이터이므로 넘기지 않는다.
            if status.get("robot_id") != expected_robot_id:
                self.get_logger().error(
                    f"토픽과 robot_id 불일치: {expected_robot_id} / "
                    f"{status.get('robot_id')}"
                )
                return

            # 현재 시각을 초 단위로 가져온다.
            now_sim_s = self.get_clock().now().nanoseconds / 1_000_000_000
            try:
                # 받은 결과를 D4의 검사·기록 기능으로 보냄.
                on_status(
                    status,
                    now_sim_s=now_sim_s,
                    received_boottime_s=received_boottime_s,
                )
            except (ValueError, KeyError, TypeError) as exc:
                # 검사하거나 기록하다 문제가 생기면 알려줌.
                self.get_logger().error(f"D4 입력 검증 또는 기록 실패: {exc}")

    # 아직 ROS2가 시작되지 않았다면 여기서 시작.
    initialized_here = not rclpy.ok()
    if initialized_here:
        rclpy.init()
    node = D4Input()
    try:
        # 로봇의 결과가 들어올 때까지 계속 기다림.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 프로그램을 끝낼 때 사용하던 기능을 정리함.
        node.destroy_node()
        if initialized_here and rclpy.ok():
            rclpy.shutdown()
