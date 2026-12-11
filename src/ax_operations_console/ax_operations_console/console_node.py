"""관제 화면 표시 중계 노드(D2). Topic 구독 전용 + HTTP GET·HEAD 표시 서버.

- publisher·service client·action client를 만들지 않는다.
  파라미터 Service도 끈다(start_parameter_services=False).
  rclpy가 기본으로 만드는 /rosout·/parameter_events 발행만 남는다.
- 판정 시각: sim time은 노드 clock(use_sim_time 매개변수), 무수신 시간은 CLOCK_BOOTTIME.
- 응답은 화면 표시 전용이며 다른 노드·Agent의 상태 원천이 아니다(계약 8절).
- 매개변수: robots_file, topics_file, topics_profile(operational|dev), map_yaml, web_dir,
  bind_address(기본 127.0.0.1), port(기본 18780), future_tolerance_s(0.1), display_grace_s(0.5)
"""
from collections import OrderedDict
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
from ax_interfaces.msg import ActuationState, FleetSnapshot, GroupTaskList, InventorySnapshot, LoadState, LocalizationHealth
from ax_interfaces.msg import RobotTaskStatus, SafetyState
from ax_interfaces.msg import ReceiptEvent
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import BatteryState

from . import console_config as cfg
from . import console_messages as cm
from .console_http import allowed_hosts, make_handler, make_server
from .console_state import Clocks, ConsoleState, judge

DEFAULT_PORT = 18780

# 계약 STATE 프로필(reliable·transient_local·keep_last 1). amcl_pose도 같은 QoS로 발행된다(B2 감독기 구독과 동일)
STATE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
MESSAGE_TYPES = {'actuation': ActuationState, 'safety': SafetyState, 'health': LocalizationHealth,
                 'executor': RobotTaskStatus, 'pose': PoseWithCovarianceStamped,
                 'battery': BatteryState, 'load': LoadState}
# 배터리는 B4와 같이 sensor QoS(best effort)로 받아 reliable·best effort 발행자 모두와 맞춘다
TOPIC_QOS = {'battery': qos_profile_sensor_data}
RECEIPT_STATES = ('PENDING_IDENTIFICATION', 'TASK_CREATED', 'DUPLICATE', 'REJECTED')
RECEIPT_HISTORY_LIMIT = 32
D2_REPORT_TTL_S = 25.
D2_REPORT_BYTE_LIMIT = 512 * 1024


# CLOCK_BOOTTIME(초)
def boot_now():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


class OperationsConsole(Node):
    """구독 → ConsoleState 갱신, HTTP 요청 시 상태 조립."""

    # 매개변수 검사 → 설정·지도 읽기 → 구독 생성 → HTTP 서버 시작
    def __init__(self):
        super().__init__('ax_operations_console', start_parameter_services=False)
        share = Path(get_package_share_directory('ax_operations_console'))

        config = share / 'config'
        robots_file = self.declare_parameter(
            'robots_file', str(config / 'console_robots_dev.yaml')).value
        topics_file = self.declare_parameter(
            'topics_file', str(config / 'console_topics.yaml')).value
        profile = self.declare_parameter('topics_profile', 'operational').value
        map_yaml = self.declare_parameter('map_yaml', default_map_yaml()).value
        self.web_dir = self.declare_parameter('web_dir', str(share / 'web')).value
        bind = self.declare_parameter('bind_address', '127.0.0.1').value
        port = self.declare_parameter('port', DEFAULT_PORT).value
        future = float(self.declare_parameter('future_tolerance_s', 0.1).value)
        grace = float(self.declare_parameter('display_grace_s', 0.5).value)
        inventory_topic = self.declare_parameter('inventory_topic', '').value
        receipt_event_topic = self.declare_parameter('receipt_event_topic', '').value
        receipt_store = self.declare_parameter('receipt_history_store', '').value
        d2_report = self.declare_parameter('d2_report_file', '').value
        snapshot_topic = self.declare_parameter('fleet_snapshot_topic', '').value
        with_load = self.declare_parameter('show_load_state', False).value

        external = cfg.check_bind(bind, port)
        cfg.check_timing(future, grace)
        source, robots = cfg.load_robots(robots_file)
        topics = cfg.load_topics(topics_file, profile)
        if inventory_topic and (not cfg.TOPIC.fullmatch(inventory_topic)
                                or (profile == 'dev' and not inventory_topic.startswith('/ax/dev/'))
                                or (profile == 'operational' and inventory_topic != '/ax/fleet/inventory')):
            raise cfg.ConfigError('Inventory topic must match the console profile')
        if receipt_event_topic and (not cfg.TOPIC.fullmatch(receipt_event_topic)
                                    or profile != 'dev' or not receipt_event_topic.startswith('/ax/dev/')):
            raise cfg.ConfigError('The receipt history display requires the development event topic')
        if receipt_store and not receipt_event_topic:
            raise cfg.ConfigError('The receipt ledger display requires a development receipt event topic')
        if d2_report and profile != 'dev':
            raise cfg.ConfigError('D2 development diagnostics require the development display profile')
        if snapshot_topic and (not cfg.TOPIC.fullmatch(snapshot_topic)
                               or (profile == 'dev' and not snapshot_topic.startswith('/ax/dev/'))
                               or (profile == 'operational' and snapshot_topic != '/ax/fleet/agent/snapshot')):
            raise cfg.ConfigError('FleetSnapshot topic must match the console profile')
        map_info, map_bytes = cfg.load_map(map_yaml)

        self.lock = threading.Lock()
        self.state = ConsoleState(robots, source, future_tolerance_s=future, display_grace_s=grace,
                                  with_inventory=bool(inventory_topic), with_load=with_load,
                                  with_fleet=bool(snapshot_topic))
        self.topics = {'profile': profile, 'tasks': topics['tasks']}
        if inventory_topic:
            self.topics['inventory'] = inventory_topic
            self.create_subscription(InventorySnapshot, inventory_topic, self.on_inventory, STATE_QOS)
        if snapshot_topic:
            self.topics['fleet_snapshot'] = snapshot_topic
            self.create_subscription(FleetSnapshot, snapshot_topic, self.on_fleet, STATE_QOS)
        self.receipt_events = OrderedDict() if receipt_event_topic else None
        if receipt_event_topic:
            self.topics['receipts'] = receipt_event_topic
            self.create_subscription(ReceiptEvent, receipt_event_topic, self.on_receipt, 50)
        if receipt_store:
            self.receipt_db = Path(receipt_store).resolve().as_uri() + '?mode=ro'
            self.receipt_reload = self.create_timer(1., self.load_receipts,
                                                    clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.d2_waiting = None
        self.d2_report_path = Path(d2_report) if d2_report else None
        self.d2_report_version = None
        if self.d2_report_path is not None:
            self.create_timer(1., self.load_d2_waiting, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.task_versions = {}
        self.eta = None
        eta_store = self.declare_parameter('eta_store', '').value
        eta_model = self.declare_parameter('eta_model_dir', '').value
        eta_catalog = self.declare_parameter('eta_catalog_file', '').value
        if any((eta_store, eta_model, eta_catalog)) and not (
                profile == 'dev' and all((eta_store, eta_model, eta_catalog))):
            raise cfg.ConfigError('ETA requires the development profile, model, catalog and read-only ledger')

        # 로봇별 6종 + 작업 목록 구독
        for robot in robots:
            for kind, relative in topics['robot'].items():
                self.create_subscription(MESSAGE_TYPES[kind],
                                         cfg.robot_topic(robot['robot_id'], relative),
                                         self.robot_callback(robot['robot_id'], kind),
                                         TOPIC_QOS.get(kind, STATE_QOS))
            if with_load and robot['role'] == 'TRANSPORTER':
                robot_id = robot['robot_id']
                self.create_subscription(LoadState, cfg.robot_topic(robot_id, 'load/state'),
                                         self.robot_callback(robot_id, 'load'), STATE_QOS)

        self.create_subscription(GroupTaskList, topics['tasks'], self.on_tasks, STATE_QOS)

        # HTTP 서버(데몬 스레드)
        handler = make_handler(self.snapshot, self.web_dir, map_info, map_bytes,
                               allowed_hosts(bind, port),
                               lambda text: self.get_logger().error(text))
        self.server = make_server(bind, port, handler)
        if eta_model:
            from .travel_eta import TravelEta

            try:
                self.eta = TravelEta(eta_store, eta_model, eta_catalog, self.eta_task_ids,
                                     lambda: self.clocks().sim, self.get_logger().warning)
            except Exception as error:
                self.get_logger().warning(f'ETA model unavailable: {error}')
        threading.Thread(target=self.server.serve_forever, name='console_http',
                         daemon=True).start()

        if external:
            self.get_logger().warn(f'외부 바인딩 {bind}:{port}: 같은 망에서 상태를 볼 수 있다(표시 전용)')

        host = bind if external else 'localhost'
        self.get_logger().info(f'관제 화면 http://{host}:{port}/ profile={profile} '
                               f'작업={topics["tasks"]} 로봇={len(robots)}대 출처={source}')

    # 현재 시각 묶음
    def clocks(self):
        return Clocks(sim=self.get_clock().now().nanoseconds * 1e-9, boot=boot_now())

    # 로봇 입력 콜백 생성기
    def robot_callback(self, robot_id, kind):
        convert = cm.CONVERTERS[kind]

        def on_message(msg):
            if kind == 'load' and msg.robot_id != robot_id:
                return
            sample = convert(msg)

            with self.lock:
                self.state.update_robot(robot_id, kind, sample, self.clocks())

        return on_message

    def on_inventory(self, msg):
        sample = cm.inventory(msg)
        with self.lock:
            self.state.update_inventory(sample, self.clocks())

    def on_fleet(self, msg):
        snapshot, mode = cm.fleet(msg)
        with self.lock:
            self.state.update_fleet(snapshot, mode, self.clocks())

    def on_receipt(self, msg):
        if not msg.receipt_event_id or not msg.zone_id:
            return
        state = cm.enum_name(RECEIPT_STATES, msg.state)
        row = {'id': msg.receipt_event_id, 'object_id': msg.object_id, 'zone': msg.zone_id,
               'task_id': msg.task_id, 'state': state}
        with self.lock:
            self.receipt_events[msg.receipt_event_id] = {**self.receipt_events.get(msg.receipt_event_id, {}), **row}
            self.receipt_events.move_to_end(msg.receipt_event_id)
            if len(self.receipt_events) > RECEIPT_HISTORY_LIMIT:
                self.receipt_events.popitem(last=False)

    def load_receipts(self):
        try:
            with closing(sqlite3.connect(self.receipt_db, uri=True, timeout=.05)) as db:
                rows = db.execute('SELECT receipt_event_id, object_id, zone_id, task_id, state, provenance, reason_code '
                                  'FROM receipt_events ORDER BY rowid DESC LIMIT ?', (RECEIPT_HISTORY_LIMIT,)).fetchall()
        except sqlite3.Error:
            return
        records = OrderedDict()
        for identifier, object_id, zone, task, state, source, reason in reversed(rows):
            records[identifier] = {'id': identifier, 'object_id': object_id, 'zone': zone, 'task_id': task,
                                   'state': cm.enum_name(RECEIPT_STATES, state), 'source': source, 'reason': reason}
        with self.lock:
            for identifier, event in self.receipt_events.items():
                records[identifier] = {**records.get(identifier, {}), **event}
                records.move_to_end(identifier)
            while len(records) > RECEIPT_HISTORY_LIMIT:
                records.popitem(last=False)
            self.receipt_events = records
        self.receipt_reload.cancel()

    # 작업 목록 콜백
    def on_tasks(self, msg):
        sample = cm.tasks(msg)

        with self.lock:
            accepted = self.state.update_tasks(sample, self.clocks())
            if self.eta is not None and accepted:
                self.task_versions = {task.task_id: (task.task_revision, task.assignment_generation)
                                      for task in msg.tasks} if sample.valid else {}

    def load_d2_waiting(self):
        try:
            info = self.d2_report_path.stat()
            version = info.st_ino, info.st_size, info.st_mtime_ns
            if version == self.d2_report_version:
                return
            with self.d2_report_path.open('rb') as stream:
                raw = stream.read(D2_REPORT_BYTE_LIMIT + 1)
            if len(raw) > D2_REPORT_BYTE_LIMIT:
                return
            report = json.loads(raw)
            stamp = float(report['captured_boottime_s'])
            waiting = {task_id: reason for task_id, reason in report['intake_waiting'].items()
                       if isinstance(reason, str) and len(reason) <= 100}
            for task_id in report['intake_waiting_for_source_surface']:
                if isinstance(task_id, str):
                    waiting[task_id] = 'WAITING_SOURCE_SURFACE'
        except (OSError, ValueError, OverflowError, KeyError, TypeError, AttributeError):
            return
        with self.lock:
            self.d2_report_version = version
            self.d2_waiting = stamp, waiting

    def eta_task_ids(self):
        with self.lock:
            tasks = judge(self.state.tasks, self.clocks(), self.state.limits['tasks'], 0.)
            if tasks['status'] != 'ok':
                return ()
            return tuple(task['task_id'] for task in tasks['value'] if task['state'] == 'RUNNING')

    # HTTP 스레드에서 부르는 상태 조립
    def snapshot(self):
        with self.lock:
            clocks = self.clocks()
            state = self.state.build_state(clocks)
            versions = self.task_versions.copy()
            if self.receipt_events is not None:
                state['receipt_history'] = list(reversed(self.receipt_events.values()))
            if (self.d2_waiting is not None and 0 <= clocks.boot - self.d2_waiting[0] < D2_REPORT_TTL_S
                    and state['tasks']['display_status'] == 'ok'):
                visible = {task['task_id'] for task in state['tasks']['value']
                           if task['state'] in ('QUEUED', 'ASSIGNED', 'RUNNING')}
                state['d2_waiting'] = {key: value for key, value in self.d2_waiting[1].items() if key in visible}

        state['topics'] = self.topics
        if self.eta is not None and state['tasks']['display_status'] == 'ok':
            visible = {task['task_id'] for task in state['tasks']['value'] if task['state'] == 'RUNNING'}
            state['travel_eta'] = {
                task_id: item['legs'] for task_id, item in self.eta.snapshot().items()
                if task_id in visible and versions.get(task_id) == (
                    item['task_revision'], item['assignment_generation'])}
        return state

    # 서버 정지
    def close(self):
        if self.eta is not None:
            self.eta.close()
        self.server.shutdown()
        self.server.server_close()


# 기본 지도: ax_localization 설치본의 maps/ax_warehouse/map.yaml
def default_map_yaml():
    try:
        share = Path(get_package_share_directory('ax_localization'))
        return str(share / 'maps' / 'ax_warehouse' / 'map.yaml')
    except Exception:
        return ''


# 진입점: 설정 오류는 한 줄로 알리고 종료 코드 2
def main(args=None):
    rclpy.init(args=args)

    try:
        node = OperationsConsole()
    except (cfg.ConfigError, OSError) as error:
        print(f'[ax_operations_console] 시작 거부: {error}', file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(2)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
