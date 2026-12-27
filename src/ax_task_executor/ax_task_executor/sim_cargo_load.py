"""
Gazebo pose·접촉 근거로 AX2 적재판의 상자 상태를 확인한다.

시험용 Gazebo 관측을 A3 LoadState로 변환하며, 실제 적재 센서나 물리 정지
판정의 대체가 아니다. 유효한 pose·contact·TF가 모두 맞을 때만 상태를 신뢰한다.
"""

from collections import deque
from itertools import product
import json
import math
from pathlib import Path
from threading import Lock
from time import monotonic
from uuid import uuid4

from ax_interfaces.msg import GroupTaskList, GroupTaskStatus, LoadState
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def stamp_ns(stamp):
    """ROS 또는 Gazebo 시간 구조체를 나노초 정수로 변환한다."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec if hasattr(stamp, 'nanosec') else (
        stamp.sec * 1_000_000_000 + stamp.nsec)


def rotation(quaternion):
    """정규화된 사원수에서 회전 행렬을 계산한다."""
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    if not math.isclose(math.hypot(x, y, z, w), 1., abs_tol=1e-4):
        raise ValueError('invalid Gazebo orientation')
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def cargo_bounds(robot, box, size, cargo_transform):
    """상자 꼭짓점을 적재판 좌표계로 옮겨 최소·최대 경계를 구한다."""
    corners = np.array(list(product(*((-side / 2, side / 2) for side in size))))
    r = rotation(robot.orientation)
    origin = np.array([robot.position.x, robot.position.y, robot.position.z])
    center = np.array([box.position.x, box.position.y, box.position.z])
    deck = cargo_transform.translation
    deck_origin = np.array([deck.x, deck.y, deck.z])
    base_local = (corners @ rotation(box.orientation).T + center - origin) @ r
    local = (base_local - deck_origin) @ rotation(cargo_transform.rotation)
    if not np.all(np.isfinite(local)):
        raise ValueError('non-finite Gazebo cargo bounds')
    return local.min(axis=0), local.max(axis=0)


def on_deck(lower, upper):
    """상자 경계가 적재판 안에 있고 높이 조건을 만족하는지 판정한다."""
    return (bool(np.all(lower[:2] > -0.36) and np.all(upper[:2] < 0.36))
            and abs(float(lower[2])) <= 0.02)


def clear_of_deck(lower, upper):
    """상자 경계가 적재판 밖으로 완전히 빠졌는지 판정한다."""
    return bool(np.any(lower[:2] > 0.36) or np.any(upper[:2] < -0.36) or upper[2] < -0.02)


def due_sample(history, now_ns):
    """Use original measurement and receipt times, never a future observation."""
    if not history or history[-1][0] > now_ns + 50_000_000:
        return None
    return next((sample for sample in reversed(history) if 0 < sample[0] <= now_ns), None)


def record_sample(history, stamp, received, data, identity):
    # Discard old evidence on a clock discontinuity, a missing entity or a
    # contact transition, including a release followed by another contact.
    if history and (stamp < history[-1][0] or identity != history[-1][3]):
        history.clear()
    if not history or stamp != history[-1][0]:
        history.append((stamp, received, data, identity))


class SimCargoLoad(Node):
    """Gazebo 관측을 읽어 시험용 적재 상태 Topic을 발행한다."""

    def __init__(self):
        super().__init__('sim_cargo_load')
        self.robot = self.declare_parameter('robot_id', '').value
        world = self.declare_parameter('world_name', 'ax_test').value
        geometry_file = self.declare_parameter('cargo_geometry_file', '').value
        self.complete_geometry = self.declare_parameter('complete_cargo_geometry', False).value
        self.geometry = json.loads(Path(geometry_file).read_text(encoding='utf-8'))
        if (not self.robot or not isinstance(self.geometry, dict) or not self.geometry
                or not all(isinstance(size, list) and len(size) == 3
                           and all(type(side) in (int, float) and math.isfinite(side) and side > 0
                                   for side in size) for size in self.geometry.values())):
            raise ValueError(
                'cargo geometry must map exact model names to a positive XYZ box size')
        self.session, self.revision, self.previous = uuid4().hex, 0, None
        self.last_ros_ns = 0
        self.lock = Lock()
        self.tasks = None
        self.poses, self.contacts = deque(maxlen=32), deque(maxlen=8)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(LoadState, f'/ax/{self.robot}/load/state', qos)
        self.create_subscription(GroupTaskList, '/ax/fleet/tasks', self.observe_tasks, qos)
        self.transport = GazeboNode()
        self.pose_topic = f'/world/{world}/dynamic_pose/info'
        self.contact_topic = f'/ax/{self.robot}/sensors/cargo_contact'
        if not (self.transport.subscribe(Pose_V, self.pose_topic, self.observe_poses)
                and self.transport.subscribe(Contacts, self.contact_topic, self.observe_contacts)):
            raise RuntimeError('Gazebo cargo observation subscription failed')
        self.create_timer(0.1, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def observe_tasks(self, message):
        with self.lock:
            self.tasks = (message, monotonic())

    def observe_poses(self, message):
        poses = {}
        for pose in message.pose:
            if pose.name == self.robot or pose.name in self.geometry:
                poses[pose.name] = pose if pose.name not in poses else None
        with self.lock:
            present = frozenset(name for name, pose in poses.items() if pose is not None)
            record_sample(self.poses, stamp_ns(message.header.stamp), monotonic(), poses, present)

    def observe_contacts(self, message):
        objects = set()
        for contact in message.contact:
            a, b = contact.collision1.name, contact.collision2.name
            for deck, box in ((a, b), (b, a)):
                if deck.startswith(self.robot + '::') and 'cargo_contact_collision' in deck:
                    objects.add(box.split('::', 1)[0])
        with self.lock:
            record_sample(
                self.contacts, stamp_ns(message.header.stamp), monotonic(), objects, objects)

    def publish_state(self):
        with self.lock:
            ros = self.get_clock().now()
            wall = monotonic()
            if ros.nanoseconds < self.last_ros_ns:
                self.session, self.revision, self.previous = uuid4().hex, 0, None
                self.tasks = None
                self.poses.clear()
                self.contacts.clear()
            tasks = self.tasks
            poses = due_sample(self.poses, ros.nanoseconds)
            contacts = due_sample(self.contacts, ros.nanoseconds)
            pending_contact = bool(self.contacts and self.contacts[-1][2] and contacts is None)
        self.last_ros_ns = ros.nanoseconds
        message = LoadState(robot_id=self.robot)
        if tasks is not None:
            snapshot, received = tasks
            if (snapshot.meta.valid and snapshot.meta.schema_version == 1
                    and snapshot.meta.source_session_id and snapshot.meta.revision > 0
                    and 0 <= wall - received < 3
                    and 0 < stamp_ns(snapshot.meta.header.stamp) <= ros.nanoseconds
                    and ros.nanoseconds - stamp_ns(snapshot.meta.header.stamp) < 3_000_000_000):
                active = [
                    task for task in snapshot.tasks
                    if task.transporter_robot_id == self.robot
                    and task.state in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)]
                if len(active) == 1:
                    message.object_id = active[0].object_id
        if message.object_id in self.geometry and poses is not None:
            state_stamp, state_received, entities, _ = poses
            touching = None
            if contacts is not None:
                contact_stamp, contact_received, labels, _ = contacts
                if (0 <= wall - contact_received < 0.5
                        and 0 < contact_stamp <= ros.nanoseconds
                        and abs(state_stamp - contact_stamp) <= 100_000_000):
                    touching = labels
            if (0 <= wall - state_received < 0.5
                    and 0 < state_stamp <= ros.nanoseconds
                    and ros.nanoseconds - state_stamp < 500_000_000
                    and entities.get(self.robot) is not None
                    and entities.get(message.object_id) is not None):
                message.contact = touching is not None and message.object_id in touching
                try:
                    cargo = self.tf.lookup_transform(self.robot + '/base_link',
                                                     self.robot + '/cargo_link', Time()).transform
                    bounds = cargo_bounds(entities[self.robot], entities[message.object_id],
                                          self.geometry[message.object_id], cargo)
                    message.in_zone = on_deck(*bounds)
                    if message.contact and message.in_zone:
                        message.state = LoadState.STOWED
                        message.source = LoadState.SOURCE_COMBINED
                    elif (self.complete_geometry and not touching and not pending_contact
                          and all(entities.get(name) is not None and clear_of_deck(
                              *cargo_bounds(entities[self.robot], entities[name], size, cargo))
                                  for name, size in self.geometry.items())):
                        message.state = LoadState.EMPTY
                        message.source = LoadState.SOURCE_GROUND_TRUTH
                except (TransformException, ValueError):
                    pass
                if message.state in (LoadState.STOWED, LoadState.EMPTY):
                    message.meta.valid = True
        fields = (
            message.object_id, message.state, message.source,
            message.contact, message.in_zone)
        if fields != self.previous:
            self.revision += 1
            self.previous = fields
        message.meta.schema_version = 1
        message.meta.source_id = 'a3_sim_cargo_load'
        message.meta.source_session_id = self.session
        message.meta.revision = self.revision
        message.meta.header.stamp = ros.to_msg()
        self.publisher.publish(message)

    def destroy_node(self):
        self.transport.unsubscribe(self.pose_topic)
        self.transport.unsubscribe(self.contact_topic)
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = SimCargoLoad()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
