"""Forward observed surfaces in registered receipt zones without inventing an object ID."""

import math
from pathlib import Path
from time import monotonic
from uuid import uuid4

from ax_interfaces.msg import ReceiptObservation, SurfaceObservation
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import yaml

from .group_model import ROBOT_ID_PATTERN
from .intake_node import DEFAULT_NAMES, EVENT_QOS, load_intake_file


def xyz(value):
    return value.x, value.y, value.z


def position_and_extent(geometry):
    center, tangent, across = map(xyz, (geometry.center, geometry.tangent, geometry.across))
    width, depth = geometry.width_m, geometry.depth_m
    if (geometry.frame_id != 'map' or not all(math.isfinite(v) for v in (*center, *tangent, *across, width, depth))
            or width <= 0 or depth <= 0 or not math.isclose(math.hypot(*tangent), 1., abs_tol=1e-5)
            or not math.isclose(math.hypot(*across), 1., abs_tol=1e-5)
            or abs(sum(a * b for a, b in zip(tangent, across))) > 1e-4):
        return None
    extent = tuple((abs(a) * width + abs(b) * depth) / 2 for a, b in zip(tangent, across))
    return center, extent, math.atan2(tangent[1], tangent[0])


def valid_surface(message, robot, camera, source, now):
    meta = message.meta
    stamp = meta.header.stamp.sec * 10**9 + meta.header.stamp.nanosec
    return (message.robot_id == robot and message.camera == camera and meta.source_id == source
            and bool(meta.source_session_id) and meta.schema_version == SurfaceObservation.SCHEMA_VERSION
            and meta.valid and meta.revision > 0 and message.roi_origin == 'c1_detection'
            and message.status == 'VALID' and message.validity_scope == 'plane_fit'
            and 0 < stamp == message.stamp_ns == message.transform_stamp_ns <= now
            and now - stamp < 1_000_000_000 and len(message.transformed) == 1
            and message.transform_status == SurfaceObservation.TRANSFORM_OK and not message.edge_clipped
            and bool(message.observation_id) and math.isfinite(message.score) and 0 < message.score <= 1.)


class SurfaceReceipt(Node):
    def __init__(self):
        super().__init__('d2_c2_receipt')
        profile_path = self.declare_parameter('zones_file', '').value
        intake_path = self.declare_parameter('intake_file', '').value
        robot = self.declare_parameter('robot_id', 'robot_1').value
        camera = self.declare_parameter('camera', 'arm_rgbd').value
        if (not profile_path or not intake_path or not ROBOT_ID_PATTERN.fullmatch(robot)
                or camera not in ('arm_rgbd', 'front_rgbd')):
            raise ValueError('C2 receipt observation requires intake zones and a registered camera')
        intake, catalog = load_intake_file(intake_path)
        profile = yaml.safe_load(Path(profile_path).read_text(encoding='utf-8'))
        zones = profile.get('zones')
        if (profile.get('map_revision') != catalog.map_revision or not isinstance(zones, dict)
                or not zones or not set(zones) <= set(intake.receipt_zones)):
            raise ValueError('C2 receipt zones must match the D2 catalog and map revision')
        for axes in zones.values():
            if (not isinstance(axes, list) or len(axes) != 3 or any(
                    not isinstance(axis, list) or len(axis) != 2
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in axis)
                    or axis[0] >= axis[1] for axis in axes)):
                raise ValueError('Expected three validated min/max bounds per receipt location')
        self.zones = zones
        self.robot, self.camera = robot, camera
        self.expected_source = f'/ax/{robot}/c2_surface'
        self.session, self.revision = uuid4().hex, 0
        self.last = {}
        self.source_session = None
        self.retired_sessions = set()
        self.source_revision = 0
        self.publisher = self.create_publisher(ReceiptObservation, DEFAULT_NAMES['observation_topic'], EVENT_QOS)
        if not self.publisher.topic_name.startswith('/ax/dev/'):
            raise ValueError('C2 receipt preparation uses a development topic')
        self.create_subscription(SurfaceObservation, f'/ax/{robot}/perception/surfaces', self.observe, EVENT_QOS)

    def observe(self, message):
        meta = message.meta
        now = self.get_clock().now().nanoseconds
        if not valid_surface(message, self.robot, self.camera, self.expected_source, now):
            return
        if meta.source_session_id in self.retired_sessions:
            return
        if meta.source_session_id != self.source_session:
            if self.source_session is not None:
                self.retired_sessions.add(self.source_session)
            self.source_session = meta.source_session_id
            self.source_revision = 0
            self.last.clear()
        if meta.revision <= self.source_revision:
            return
        self.source_revision = meta.revision
        shape = position_and_extent(message.transformed[0])
        if shape is None:
            return
        position, extent, yaw = shape
        zones = [key for key, bounds in self.zones.items() if all(
            low <= p - e and p + e <= high for (low, high), p, e in zip(bounds, position, extent))]
        if len(zones) != 1:
            return
        zone = zones[0]
        last = self.last.get(zone)
        wall = monotonic()
        if last is not None:
            last_observation, last_seen, last_class, anchor = last
            if last_observation == message.observation_id:
                return
            if (wall - last_seen < 3. and last_class == message.class_id
                    and math.dist(position, anchor) < .10):
                self.last[zone] = message.observation_id, wall, last_class, anchor
                return
            if wall - last_seen < .5:
                return
        self.last[zone] = message.observation_id, wall, message.class_id, position
        self.revision += 1
        output = ReceiptObservation(observation_id='obs-' + uuid4().hex, zone_id=zone,
                                    object_class=message.class_id, identity_confidence=0.,
                                    source=ReceiptObservation.SOURCE_SENSOR)
        output.meta.header.stamp = meta.header.stamp
        output.meta.header.frame_id = 'map'
        output.meta.schema_version, output.meta.revision, output.meta.valid = 1, self.revision, True
        output.meta.source_id, output.meta.source_session_id = 'd2_c2_receipt', self.session
        output.pose.header = output.meta.header
        output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = position
        output.pose.pose.orientation.z = math.sin(yaw / 2.)
        output.pose.pose.orientation.w = math.cos(yaw / 2.)
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = None
    try:
        node = SurfaceReceipt()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
