"""Verify a named Gazebo object within a registered destination's approved test bounds."""

import json
import math
from pathlib import Path
from threading import Lock
from uuid import uuid4

from . import group_model as gm
from .group_events import ObservationReceived
from .runtime import boottime_s


def inside_bounds(position, bounds):
    return all(math.isfinite(value) and lower <= value <= upper
               for value, (lower, upper) in zip(position, bounds))


def _box_extents(orientation, half_size):
    x, y, z, w = orientation
    rows = (
        (1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
        (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
        (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)),
    )
    return tuple(sum(abs(component) * length for component, length in zip(row, half_size)) for row in rows)


class SimPlacement:
    def __init__(self, filename, catalog, map_info=''):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        config = json.loads(Path(filename).read_text(encoding='utf-8'))
        if (not isinstance(config, dict) or config.get('approved') is not True
                or config.get('map_revision') != catalog.map_revision
                or not isinstance(config.get('locations'), dict)
                or not isinstance(config.get('world'), str) or not config['world']):
            raise ValueError('Gazebo placement configuration requires matching map revision')
        frame = config.get('frame', 'world')
        if frame not in ('world', 'map'):
            raise ValueError('Gazebo placement frame must be world or map')
        self.map_transform = None
        if frame == 'map':
            import yaml

            if not map_info:
                raise ValueError('Gazebo placement in map coordinates requires map_info')
            info = yaml.safe_load(Path(map_info).read_text(encoding='utf-8'))
            if (info.get('map_revision') != catalog.map_revision
                    or info['world']['gz_world'] != config['world']):
                raise ValueError('Placement and adopted map must use the same Gazebo world')
            transform = info['T_world_map']['initial']
            self.map_transform = tuple(transform[key] for key in ('x_m', 'y_m', 'yaw_rad'))
            if not all(math.isfinite(value) for value in self.map_transform):
                raise ValueError('Invalid Gazebo-to-map placement transform')
        self.objects = None
        if 'objects' in config:
            self.objects = {}
            if not isinstance(config['objects'], dict) or not config['objects']:
                raise ValueError('Expected a registered object geometry map')
            for object_id, row in config['objects'].items():
                if not isinstance(row, dict) or not gm.ID_PATTERN.fullmatch(object_id):
                    raise ValueError('Invalid registered placement object')
                entity, dimensions = row.get('entity'), row.get('size_xyz_m')
                if (not isinstance(entity, str) or not entity
                        or not isinstance(dimensions, list) or len(dimensions) != 3
                        or not all(type(value) in (int, float) and math.isfinite(value) and value > 0
                                   for value in dimensions)):
                    raise ValueError(f'Invalid placement geometry for {object_id}')
                self.objects[object_id] = entity, tuple(value * .5 for value in dimensions)
            if len({entity for entity, _ in self.objects.values()}) != len(self.objects):
                raise ValueError('An entity can identify only one registered placement object')
        self.locations = {}
        for location_id, zone in config['locations'].items():
            location = catalog.get(location_id)
            bounds = zone.get('bounds_xyz') if isinstance(zone, dict) else None
            if (not isinstance(zone, dict) or location is None
                    or zone.get('location_revision') != location['location_revision']
                    or not isinstance(bounds, list) or len(bounds) != 3
                    or not all(isinstance(axis, list) and len(axis) == 2
                               and all(type(value) in (int, float) and math.isfinite(value)
                                       for value in axis) and axis[0] < axis[1] for axis in bounds)):
                raise ValueError(f'invalid placement bounds or revision for {location_id}')
            self.locations[location_id] = bounds
        self.session = uuid4().hex
        self.lock = Lock()
        self.sample = None
        self.watched = set()
        self.windows = {}
        self.last_ros = 0.
        self.transport = Node()
        self.topic = f'/world/{config["world"]}/dynamic_pose/info'
        if not self.transport.subscribe(Pose_V, self.topic, self.observe):
            raise RuntimeError('Gazebo placement pose subscription failed')

    def observe(self, message):
        received = boottime_s()
        with self.lock:
            if self.sample is not None and received - self.sample[1] < 0.05:
                return
            watched = self.watched
        positions = {}
        for item in message.pose:
            if item.name not in watched:
                continue
            p, q = item.position, item.orientation
            positions[item.name] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)) if item.name not in positions else None
        stamp = message.header.stamp
        with self.lock:
            if self.sample is not None and received < self.sample[1]:
                return
            self.sample = (stamp.sec + stamp.nsec * 1e-9, received, positions)

    def _target(self, object_id):
        if self.objects is None:
            return object_id, None
        return self.objects.get(object_id, ('', None))

    def _contained_pose(self, pose, half_size, bounds):
        if pose is None:
            return None
        position, rotation = pose
        if not all(math.isfinite(value) for value in position):
            return None
        if half_size is not None and not math.isclose(math.hypot(*rotation), 1., abs_tol=1e-5):
            return None
        if self.map_transform is not None:
            x, y, yaw = self.map_transform
            px, py, pz = position
            cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
            dx, dy = px - x, py - y
            position = cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy, pz
            qx, qy, qz, qw = rotation
            cos_half, sin_half = math.cos(yaw * .5), math.sin(yaw * .5)
            rotation = (cos_half * qx + sin_half * qy, cos_half * qy - sin_half * qx,
                        cos_half * qz - sin_half * qw, cos_half * qw + sin_half * qz)
        if half_size is not None:
            extents = _box_extents(rotation, half_size)
            if not all(lo <= value - extent and value + extent <= hi
                       for value, extent, (lo, hi) in zip(position, extents, bounds)):
                return None
        elif not inside_bounds(position, bounds):
            return None
        return position, rotation if half_size is not None else None

    @staticmethod
    def _stable(previous, actual, half_size):
        if math.dist(previous[0], actual[0]) > .01:
            return False
        if half_size is None:
            return True
        dot = min(1., abs(sum(a * b for a, b in zip(previous[1], actual[1]))))
        # Bound the movement of every corner caused by the object's rotation.
        return 2. * math.hypot(*half_size) * math.sqrt(1. - dot*dot) <= .01

    def publish(self, runtime, clock):
        states = runtime.states()
        pending = [(state, state.steps.get('unload_place')) for state in states if state.assignment is not None
                   and state.task_state not in gm.TERMINAL_TASK_STATES]
        pending = [(state, unload) for state, unload in pending
                   if unload is not None and unload.status == 'SUCCEEDED'
                   and state.spec.destination_location_id in self.locations]
        with self.lock:
            self.watched = {self._target(state.spec.object_id)[0] for state, _ in pending}
            sample = self.sample
        if clock.sim_time_s < self.last_ros:
            self.session = uuid4().hex
            self.windows.clear()
        self.last_ros = clock.sim_time_s
        active = set()
        for state, unload in pending:
            spec, assignment = state.spec, state.assignment
            bounds = self.locations[spec.destination_location_id]
            key = (spec.task_id, spec.task_revision, assignment.assignment_generation)
            active.add(key)
            prior, since, last_stamp, revision = self.windows.get(key, (None, 0., 0., 0))
            fresh = (sample is not None and 0 <= unload.finished_sim_s < sample[0] <= clock.sim_time_s
                     and unload.finished_boottime_s < sample[1]
                     and clock.sim_time_s - sample[0] <= 0.3
                     and 0 <= clock.boottime_s - sample[1] <= 0.3)
            entity, half = self._target(spec.object_id)
            pose = sample[2].get(entity) if fresh and entity else None
            placed = self._contained_pose(pose, half, bounds)
            if placed is None:
                prior, since, last_stamp = None, 0., 0.
            elif sample[0] != last_stamp:
                if (prior is None or not 0 < sample[0] - last_stamp <= 0.3
                        or not self._stable(prior, placed, half)):
                    prior, since = placed, sample[0]
                last_stamp = sample[0]
            valid = prior is not None and last_stamp - since >= 0.5
            revision += 1
            self.windows[key] = (prior, since, last_stamp, revision)
            obs = gm.Observation('PLACEMENT', assignment.manipulator_robot_id, spec.object_id,
                                 int(valid), 'd2_sim_placement', self.session, revision, valid,
                                 sample[0] if fresh else clock.sim_time_s, sample[1] if fresh else clock.boottime_s,
                                 gm.PROVENANCE_LIVE)
            runtime.handle(spec.task_id, ObservationReceived(obs))
        self.windows = {key: value for key, value in self.windows.items() if key in active}

    def close(self):
        self.transport.unsubscribe(self.topic)
