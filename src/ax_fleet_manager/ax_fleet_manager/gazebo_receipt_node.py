"""Publish actual Gazebo intake observations in the D2 development namespace."""

from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
from threading import Lock
from time import monotonic
from uuid import uuid4

from ax_interfaces.msg import ReceiptEvent, ReceiptObservation, SurfaceObservation
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
import yaml

from .c2_receipt_node import position_and_extent, valid_surface, xyz
from .group_model import ID_PATTERN, ROBOT_ID_PATTERN
from .intake_node import DEFAULT_NAMES, load_intake_file


@dataclass
class Arrival:
    position: tuple
    yaw: float
    since_ns: int
    last_ns: int
    emitted: bool = False
    attempts: int = 0
    last_attempt_wall: float = float('-inf')
    pending_observations: tuple = ()


def _pair(values):
    return (isinstance(values, list) and len(values) == 2
            and all(type(value) in (int, float) and math.isfinite(value) for value in values)
            and values[0] < values[1])


class GazeboReceipt(Node):
    def __init__(self):
        super().__init__('d2_gazebo_receipt')
        profile_path = self.declare_parameter('profile', '').value
        intake_path = self.declare_parameter('intake_file', '').value
        map_path = self.declare_parameter('map_info', '').value
        if not (profile_path and intake_path and map_path
                and self.get_parameter('use_sim_time').value):
            raise ValueError('Gazebo receipt requires a profile, D2 intake, adopted map and simulated time')
        intake, catalog = load_intake_file(intake_path)
        profile = yaml.safe_load(Path(profile_path).read_text(encoding='utf-8'))
        info = yaml.safe_load(Path(map_path).read_text(encoding='utf-8'))
        if (profile.get('simulation_only') is not True or profile.get('world') != 'ax_test'
                or profile.get('map_revision') != catalog.map_revision
                or info['map_revision'] != catalog.map_revision):
            raise ValueError('Gazebo receipt objects and D2 must use the same adopted map and world')
        transform = info['T_world_map']['initial']
        self.tx, self.ty = transform['x_m'], transform['y_m']
        self.yaw = transform['yaw_rad']
        if not all(math.isfinite(value) for value in (self.tx, self.ty, self.yaw)):
            raise ValueError('Invalid Gazebo-to-map transform')
        self.cos_yaw, self.sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        self.zones = profile['zones']
        if (not isinstance(self.zones, dict) or not self.zones or not set(self.zones) <= set(intake.receipt_zones)
                or any(not isinstance(bounds, list) or len(bounds) != 3
                       or not all(_pair(axis) for axis in bounds) for bounds in self.zones.values())):
            raise ValueError('Intake bounds must describe registered receipt locations')
        self.objects = {}
        self.detector_classes = {}
        objects = profile['objects']
        if not isinstance(objects, dict) or not 1 <= len(objects) <= 64:
            raise ValueError('Expected between 1 and 64 registered Gazebo object identities')
        for ident, spec in objects.items():
            entity, kind, size = spec['entity'], spec['object_class'], spec['size_xyz_m']
            if (not ID_PATTERN.fullmatch(ident) or not ID_PATTERN.fullmatch(kind)
                    or not isinstance(entity, str) or not entity or entity in self.objects
                    or len(size) != 3 or not all(type(value) in (int, float) and math.isfinite(value)
                                                and value > 0 for value in size)):
                raise ValueError('Invalid Gazebo receipt object identity or dimensions')
            self.objects[entity] = ident, kind, tuple(value / 2. for value in size)
            detector_class = spec.get('detector_class', 'box')
            if not isinstance(detector_class, str) or not ID_PATTERN.fullmatch(detector_class):
                raise ValueError('Invalid detector class for the Gazebo sample')
            self.detector_classes[entity] = detector_class
        self.require_surface = self.declare_parameter('require_surface', False).value
        self.surface_samples = deque(maxlen=16)
        if self.require_surface:
            self.surface_robot = self.declare_parameter('surface_robot_id', '').value
            self.surface_camera = self.declare_parameter('surface_camera', '').value
            if (not ROBOT_ID_PATTERN.fullmatch(self.surface_robot)
                    or self.surface_camera not in ('arm_rgbd', 'front_rgbd')):
                raise ValueError('Gazebo surface intake requires an active robot and RGB-D camera')
            self.surface_source = f'/ax/{self.surface_robot}/c2_surface'
            self.create_subscription(SurfaceObservation, f'/ax/{self.surface_robot}/perception/surfaces',
                                     self.observe_surface, QoSProfile(depth=16))
        self.lock = Lock()
        self.sample = None
        self.last_stamp = 0
        self.arrivals = {}
        self.session = uuid4().hex
        self.revision = 0
        self.publisher = self.create_publisher(ReceiptObservation, DEFAULT_NAMES['observation_topic'],
                                               QoSProfile(depth=50))
        if not self.publisher.topic_name.startswith('/ax/dev/'):
            raise ValueError('Gazebo receipt observations require a development topic')
        self.create_subscription(ReceiptEvent, DEFAULT_NAMES['event_topic'], self.receive_event,
                                 QoSProfile(depth=50))
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GazeboNode

        self.transport = GazeboNode()
        self.topic = '/world/ax_test/dynamic_pose/info'
        if not self.transport.subscribe(Pose_V, self.topic, self.observe):
            raise RuntimeError('Gazebo receipt pose subscription failed')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.1, self.publish_arrivals, clock=self.steady)

    def observe(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nsec
        poses = {}
        for item in message.pose:
            if item.name not in self.objects:
                continue
            p, q = item.position, item.orientation
            poses[item.name] = None if item.name in poses else (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        with self.lock:
            self.sample = stamp, monotonic(), poses

    def receive_event(self, message):
        for entity, (object_id, _, _) in self.objects.items():
            arrival = self.arrivals.get(entity)
            if (object_id == message.object_id and arrival is not None and arrival[0] == message.zone_id
                    and any(identifier in message.observation_ids for identifier in arrival[1].pending_observations)):
                arrival[1].emitted = True
                return

    def observe_surface(self, message):
        now = self.get_clock().now().nanoseconds
        if not valid_surface(message, self.surface_robot, self.surface_camera, self.surface_source, now):
            return
        geometry = message.transformed[0]
        shape = position_and_extent(geometry)
        normal = xyz(geometry.normal)
        if (shape is None or not all(math.isfinite(value) for value in normal)
                or normal[2] < .98 or not math.isclose(math.hypot(*normal), 1., abs_tol=.01)):
            return
        dimensions = sorted((geometry.width_m, geometry.depth_m))
        self.surface_samples.append((message.stamp_ns, monotonic(), message.class_id, shape[0], dimensions))

    def matched_surfaces(self, now, pose_stamp, localized):
        if not self.require_surface:
            return localized.keys()
        matched = set()
        wall = monotonic()
        for stamp, received, category, center, observed_size in self.surface_samples:
            if not (0 <= now - stamp < 600_000_000 and abs(stamp - pose_stamp) < 300_000_000
                    and 0 <= wall - received < 1.):
                continue
            candidates = []
            for entity, location in localized.items():
                if location is None or self.detector_classes[entity] != category:
                    continue
                position, _, zones = location
                hx, hy, hz = self.objects[entity][2]
                sides = sorted((2 * hx, 2 * hy))
                if (len(zones) == 1 and math.dist(position[:2], center[:2]) <= min(hx, hy) * .5
                        and abs(center[2] - position[2] - hz) <= .02
                        and all(actual * .2 <= observed <= actual + .02
                                for observed, actual in zip(observed_size, sides))):
                    candidates.append(entity)
            if len(candidates) == 1:
                matched.add(candidates[0])
        return matched

    def locate(self, values, half):
        if values is None or not all(math.isfinite(x) for x in values):
            return None
        x, y, z, qx, qy, qz, qw = values
        if not math.isclose(math.hypot(qx, qy, qz, qw), 1., abs_tol=1e-5) or 1 - 2 * (qx*qx + qy*qy) < .999:
            return None
        dx, dy = x - self.tx, y - self.ty
        position = self.cos_yaw * dx + self.sin_yaw * dy, -self.sin_yaw * dx + self.cos_yaw * dy, z
        yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz)) - self.yaw
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        extents = c * half[0] + s * half[1], s * half[0] + c * half[1], half[2]
        matches = [zone for zone, bounds in self.zones.items()
                   if all(lo <= value - extent and value + extent <= hi
                          for value, extent, (lo, hi) in zip(position, extents, bounds))]
        return position, yaw, matches

    def publish_arrivals(self):
        with self.lock:
            sample = self.sample
        if sample is None:
            return
        stamp, wall, poses = sample
        now = self.get_clock().now().nanoseconds
        if not 0 < stamp <= now or now - stamp > 300_000_000 or monotonic() - wall > .3:
            return
        if stamp == self.last_stamp:
            return
        if stamp < self.last_stamp:
            self.arrivals.clear()
            self.surface_samples.clear()
            self.session = uuid4().hex
            self.revision = 0
        self.last_stamp = stamp
        localized = {entity: self.locate(poses.get(entity), half)
                     for entity, (_, _, half) in self.objects.items()}
        matched = self.matched_surfaces(now, stamp, localized)
        for entity, (object_id, kind, _) in self.objects.items():
            current = localized[entity]
            previous = self.arrivals.get(entity)
            if current is None:
                if previous is not None and not previous[1].emitted:
                    self.arrivals.pop(entity)
                continue
            position, yaw, zones = current
            if len(zones) != 1:
                # Ambiguous or outside geometry cannot start an intake.
                if not zones or (previous is not None and not previous[1].emitted):
                    self.arrivals.pop(entity, None)
                continue
            zone = zones[0]
            if (previous is not None and previous[0] == zone
                    and (previous[1].emitted or previous[1].attempts >= 3)):
                continue
            entry = previous[1] if previous is not None and previous[0] == zone else None
            if (entry is None or stamp - entry.last_ns > 300_000_000
                    or math.dist(entry.position, position) > .01
                    or abs(math.remainder(entry.yaw - yaw, 2 * math.pi)) > .02):
                entry = Arrival(position, yaw, stamp, stamp)
                self.arrivals[entity] = zone, entry
            entry.last_ns = stamp
            send_time = monotonic()
            if (stamp - entry.since_ns < 500_000_000 or send_time - entry.last_attempt_wall < 1.
                    or entity not in matched or not self.publisher.get_subscription_count()):
                continue
            self.revision += 1
            msg = ReceiptObservation(observation_id='obs-' + uuid4().hex, zone_id=zone,
                                     object_id=object_id, object_class=kind, identity_confidence=1.,
                                     source=ReceiptObservation.SOURCE_GROUND_TRUTH)
            msg.meta.header.stamp = Time(nanoseconds=stamp).to_msg()
            msg.meta.header.frame_id = 'map'
            msg.meta.source_id = 'd2_gazebo_surface_receipt' if self.require_surface else 'd2_gazebo_receipt'
            msg.meta.source_session_id = self.session
            msg.meta.schema_version, msg.meta.revision, msg.meta.valid = 1, self.revision, True
            msg.pose.header = msg.meta.header
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            p.x, p.y, p.z = position
            q.z, q.w = math.sin(yaw / 2.), math.cos(yaw / 2.)
            self.publisher.publish(msg)
            entry.attempts += 1
            entry.last_attempt_wall = send_time
            entry.pending_observations += (msg.observation_id,)

    def destroy_node(self):
        self.transport.unsubscribe(self.topic)
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = GazeboReceipt()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
