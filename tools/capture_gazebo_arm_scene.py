"""Capture Gazebo model poses and stationary AX_1 joints for an offline plan draft."""

import argparse
from copy import deepcopy
from collections import deque
import hashlib
import json
import math
from pathlib import Path
from threading import Lock
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from ax_interfaces.msg import CandidateSetList
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from arm_geometry import ARM_JOINTS, ArmGeometry
from gazebo_arm_scene import dynamic_box_dimensions, dynamic_model_names, map_from_world, validated_stock_clone
from gazebo_arm_scene import verified_warehouse


def convert_pose(position, orientation, origin, rotation):
    return {'position': (origin + rotation.apply(position)).tolist(),
            'orientation': (rotation * orientation).as_quat().tolist()}


def box_path(config, dimensions, operation, workpiece):
    """Prepare a top-down draft from an observed box or a configured placement center."""
    fields = {'approach_m', 'retreat_m'}
    if operation == 'PLACE':
        fields.update(('place_center_xyz_m', 'place_yaw_rad'))
    if not isinstance(config, dict) or config.keys() != fields or operation not in ('PICK', 'PLACE'):
        raise ValueError('Automatic box paths need approach/retreat distances and a center/yaw for PLACE')
    approach, retreat = (float(config[key]) for key in ('approach_m', 'retreat_m'))
    if not all(math.isfinite(value) and value > 0 for value in (approach, retreat)):
        raise ValueError('Automatic path distances must be finite and positive')
    if operation == 'PICK':
        center = np.asarray(workpiece['position'])
        box_rotation = Rotation.from_quat(workpiece['orientation'])
        if box_rotation.as_matrix()[2, 2] < .999:
            raise ValueError('Automatic top-down pickup requires an upright box')
    else:
        center = np.asarray(config['place_center_xyz_m'], dtype=float)
        yaw = float(config['place_yaw_rad'])
        if center.shape != (3,) or not np.all(np.isfinite(center)) or not math.isfinite(yaw):
            raise ValueError('Automatic placement requires a finite scene-frame center and heading')
        box_rotation = Rotation.from_euler('z', yaw)
    contact = center + box_rotation.apply([0., 0., dimensions[2] / 2])
    tcp = box_rotation * Rotation.from_euler('x', math.pi)
    outward = -tcp.apply([0., 0., 1.])
    carrying = operation == 'PLACE'
    points = [{'position': (contact + outward * distance).tolist(),
               'orientation': tcp.as_quat().tolist(), 'carrying': loaded}
              for distance, loaded in ((approach, carrying), (0., carrying), (retreat, not carrying))]
    return {'waypoints': points[:2], 'post_contact_waypoints': points[2:],
            'tcp_payload': {'position': [0., 0., float(dimensions[2] / 2)],
                            'orientation': [0., 0., 0., 1.], 'size_xyz_m': dimensions.tolist()}}


class SceneCapture:
    def __init__(self, node, robot_id, requested_models, arm_robots, object_id=None, candidate_id=None):
        self.node = node
        self.wanted = requested_models
        self.lock = Lock()
        self.scenes = deque(maxlen=64)
        self.joints = {}
        self.arm_robots = arm_robots
        self.object_id = object_id
        self.candidate_id = candidate_id
        self.candidates = None
        self.robot_id = robot_id
        self.transport = GazeboNode()
        self.topic = '/world/ax_test/dynamic_pose/info'
        if not self.transport.subscribe(Pose_V, self.topic, self.on_scene):
            raise RuntimeError('Gazebo pose stream unavailable')
        for robot in self.arm_robots:
            node.create_subscription(JointState, f'/ax/{robot}/joint_states',
                                     lambda message, robot=robot: self.on_joints(robot, message),
                                     qos_profile_sensor_data)
        if self.object_id is not None:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(CandidateSetList, f'/ax/{robot_id}/manipulation/candidates',
                                     self.on_candidates, qos)
    def on_candidates(self, message):
        self.candidates = (message, time.monotonic()) if message.robot_id == self.robot_id else None

    def on_scene(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nsec
        models = {}
        for entry in message.pose:
            if entry.name not in self.wanted:
                continue
            if entry.name in models:
                models.clear()
                break
            p, q = entry.position, entry.orientation
            position, orientation = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
            if (not all(math.isfinite(value) for value in (*position, *orientation))
                    or not math.isclose(math.hypot(*orientation), 1., abs_tol=1e-5)):
                models.clear()
                break
            models[entry.name] = position, Rotation.from_quat(orientation)
        with self.lock:
            if models.keys() != self.wanted or (self.scenes and self.scenes[-1][0] > stamp):
                self.scenes.clear()
            if models.keys() == self.wanted:
                self.scenes.append((stamp, time.monotonic(), models))

    def on_joints(self, robot, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        names = message.name
        if (len(set(names)) != len(names) or len(names) != len(message.position)
                or len(names) != len(message.velocity) or not set(ARM_JOINTS) <= set(names)):
            self.joints.pop(robot, None)
            return
        indices = [names.index(name) for name in ARM_JOINTS]
        positions, speeds = ([values[index] for index in indices]
                             for values in (message.position, message.velocity))
        if (not all(math.isfinite(value) for value in (*positions, *speeds))
                or any(abs(speed) > .01 for speed in speeds)):
            self.joints.pop(robot, None)
            return
        self.joints[robot] = stamp, time.monotonic(), positions

    def ready(self):
        with self.lock:
            scenes = tuple(self.scenes)
        joints = self.joints.copy()
        if not scenes or joints.keys() != self.arm_robots:
            return None
        now = self.node.get_clock().now().nanoseconds
        wall = time.monotonic()
        scene = scenes[-1]
        if (any(abs(scene[0] - sample[0]) > 50_000_000 for sample in joints.values())
                or not all(0 < sample[0] <= now and now - sample[0] <= 150_000_000
                           and wall - sample[1] <= .25 for sample in (scene, *joints.values()))):
            return None
        recent = [sample for sample in scenes if 0 <= scene[0] - sample[0] <= 150_000_000
                  and wall - sample[1] <= 1.]
        if not recent or scene[0] - recent[0][0] < 100_000_000:
            return None
        for sample in recent:
            for entity, (position, orientation) in sample[2].items():
                new_position, new_orientation = scene[2][entity]
                if (math.dist(position, new_position) > .005
                        or (orientation.inv() * new_orientation).magnitude() > .015):
                    return None
        candidate = self._candidate_at(scene[0], now, wall)
        if self.object_id is not None and candidate is None:
            return None
        return scene, joints, candidate

    def _candidate_at(self, scene_stamp, now, wall):
        if self.candidates is None or wall - self.candidates[1] > .5:
            return None
        snapshot = self.candidates[0]
        if not snapshot.meta.valid or snapshot.meta.source_id != 'c3_candidate_publisher':
            return None
        matched = [item for item in snapshot.candidate_sets
                   if item.robot_id == self.robot_id and item.object_id == self.object_id
                   and item.meta.schema_version == 1 and item.meta.revision > 0 and item.meta.valid
                   and item.meta.source_id == 'c3_candidate_publisher'
                   and item.meta.source_session_id == snapshot.meta.source_session_id]
        if len(matched) != 1:
            return None
        current = matched[0]
        stamp = current.meta.header.stamp.sec * 10**9 + current.meta.header.stamp.nanosec
        if (stamp <= 0 or not 0 <= now - stamp <= 300_000_000
                or abs(scene_stamp - stamp) > 200_000_000):
            return None
        ids = [self.candidate_id] if self.candidate_id else current.default_ranking
        by_id = {item.candidate_id: item for item in current.candidates
                 if item.reachable and item.collision_free and item.tool_target.header.frame_id == 'map'}
        if len(by_id) != len(current.candidates):
            return None
        item = next((by_id[identifier] for identifier in ids if identifier in by_id), None)
        if item is None:
            return None
        return snapshot, current, item.candidate_id

    def close(self):
        self.transport.unsubscribe(self.topic)


def capture(profile, timeout):
    if profile.get('simulation_only') is not True:
        raise ValueError('The scene profile must expressly select Gazebo')
    robot = profile['robot_id']
    if robot not in ('robot_1', 'robot_3'):
        raise ValueError('The robot must have the AX_1 arm')
    world_file = str(Path(profile['world_file']).resolve(strict=True))
    map_file = str(Path(profile['map_info_file']).resolve(strict=True))
    _, info, digest = verified_warehouse(world_file, map_file)
    origin, rotation = map_from_world(info)
    dynamic = dynamic_model_names(world_file)
    simulation = profile.get('simulation_manifest')
    if simulation is not None and validated_stock_clone(simulation, digest):
        dynamic.add('sample_fit_medium_02')
    other_entities = dict(profile.get('scene_entities', {}))
    if set(other_entities) & (dynamic | {robot}):
        raise ValueError('Runtime obstacle names must differ from the warehouse models and active robot')
    contact_model = profile.get('contact_model', '')
    if contact_model and contact_model not in dynamic:
        raise ValueError('The excluded contact object must be a dynamic model in the warehouse')
    generated = profile.get('automatic_box_path')
    dimensions = None
    if generated is not None:
        if (not contact_model or {'candidate', 'candidate_snapshot', 'waypoints', 'post_contact_waypoints',
                                  'tcp_payload', 'candidate_geometry_draft_file'} & profile.keys()
                or profile.get('use_live_candidate')):
            raise ValueError('Automatic box path needs the contact entity and its own waypoint mode')
        dimensions = dynamic_box_dimensions(world_file, map_file, contact_model, simulation)
    frame = profile.get('frame_id', 'map')
    cargo_robot = None
    if frame != 'map':
        cargo_robot, separator, cargo_link = frame.partition('/')
        if (separator != '/' or cargo_robot not in ('robot_2', 'robot_4')
                or cargo_link != 'cargo_link'):
            raise ValueError('A cargo-frame scene requires the assigned transport robot')
    peer_robot = profile.get('peer_robot_id', cargo_robot)
    if peer_robot and (peer_robot not in ('robot_2', 'robot_4') or (cargo_robot and cargo_robot != peer_robot)):
        raise ValueError('The peer robot must match the assigned transport robot')
    if peer_robot and peer_robot not in other_entities:
        other_entities[peer_robot] = {'shapes': ArmGeometry(robot_model='AX_2').obstacle_shapes([])}
    required_stops = profile.get('required_stops', {})
    if not isinstance(required_stops, dict) or not set(required_stops) <= {robot, peer_robot}:
        raise ValueError('Required stops must belong to the assigned robots')
    fleet = profile.get('active_robots', [robot])
    if (not isinstance(fleet, list) or robot not in fleet
            or set(fleet) - {'robot_1', 'robot_2', 'robot_3', 'robot_4'}):
        raise ValueError('Active Gazebo robot IDs must include the planning robot')
    fleet = set(fleet)
    automatic_ax1 = (fleet & {'robot_1', 'robot_3'}) - ({robot} | set(other_entities))
    automatic_ax2 = (fleet & {'robot_2', 'robot_4'}) - set(other_entities)
    if automatic_ax2:
        boxes = ArmGeometry(robot_model='AX_2').obstacle_shapes([])
        other_entities.update({item: {'shapes': boxes} for item in automatic_ax2})

    rclpy.init(args=[])
    node = Node('gazebo_arm_scene_capture',
                parameter_overrides=[Parameter('use_sim_time', value=True)])
    source = None
    cargo_tf = None
    draft = None
    try:
        tf_buffer = Buffer(node=node) if cargo_robot else None
        listener = TransformListener(tf_buffer, node) if tf_buffer is not None else None
        from_c3 = profile.get('use_live_candidate', False)
        draft_path = profile.get('candidate_geometry_draft_file')
        if type(from_c3) is not bool:
            raise ValueError('use_live_candidate must be a boolean')
        if from_c3 and draft_path:
            raise ValueError('Select a live screened candidate or an unapproved geometry draft')
        if draft_path and (frame != 'map' or not contact_model or profile['execution']['operation'] != 'PICK'
                           or {'candidate', 'candidate_snapshot', 'waypoints'} & profile.keys()):
            raise ValueError('Geometry draft capture needs a map-frame PICK and its contact model')
        if from_c3 and (frame != 'map' or not contact_model or profile['execution']['operation'] != 'PICK'
                        or {'candidate', 'candidate_snapshot', 'waypoints'} & profile.keys()):
            raise ValueError('Live C3 selection needs a PICK draft and the named contact model')
        object_id = profile['execution']['object_id'] if from_c3 else None
        source = SceneCapture(node, robot, dynamic | fleet | set(other_entities), {robot} | automatic_ax1,
                              object_id=object_id, candidate_id=profile.get('candidate_id'))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            sample = source.ready()
            if sample is not None:
                if not at_intake_stops(sample[0][2], required_stops, origin, rotation):
                    continue
                if tf_buffer is not None:
                    try:
                        fixed = tf_buffer.lookup_transform(f'{cargo_robot}/base_link', frame, Time())
                    except TransformException:
                        continue
                    if fixed.header.stamp.sec or fixed.header.stamp.nanosec:
                        raise ValueError('Expected the static cargo transform relative to the transporter')
                    cargo_tf = fixed.transform
                if draft_path:
                    try:
                        with Path(draft_path).open('rb') as stream:
                            raw = stream.read(64 * 1024 + 1)
                    except FileNotFoundError:
                        continue
                    if len(raw) > 64 * 1024:
                        raise ValueError('Geometry draft exceeds 64 KiB')
                    candidate_draft = json.loads(raw)
                    geometry = candidate_draft['plan']
                    if (candidate_draft.get('simulation_only') is not True
                            or candidate_draft.get('approved') is not False
                            or geometry['reason'] != 'UNSCREENED_GEOMETRY_DRAFT'):
                        raise ValueError('Expected an unapproved C3 geometry draft')
                    if (geometry['robot_id'] != robot or geometry['object_id'] != profile['execution']['object_id']
                            or abs(sample[0][0] - candidate_draft['stamp_ns']) > 200_000_000):
                        continue
                    draft = candidate_draft
                break
        else:
            raise RuntimeError('No fresh synchronized Gazebo model and stationary arm sample')
    finally:
        if source is not None:
            source.close()
        node.destroy_node()
        rclpy.try_shutdown()

    scene, joints, candidate = sample
    models = scene[2]
    base_anchor = dict(convert_pose(*models[robot], origin, rotation), frame_id='map')
    scene_origin, scene_rotation = origin, rotation
    map_pose_of_frame = None
    if cargo_tf is not None:
        cargo_p, cargo_q = cargo_tf.translation, cargo_tf.rotation
        model_position, model_rotation = models[cargo_robot]
        world_position = model_position + model_rotation.apply([cargo_p.x, cargo_p.y, cargo_p.z])
        world_rotation = model_rotation * Rotation.from_quat([cargo_q.x, cargo_q.y, cargo_q.z, cargo_q.w])
        map_pose_of_frame = convert_pose(world_position, world_rotation, origin, rotation)
        scene_rotation = world_rotation.inv()
        scene_origin = -scene_rotation.apply(world_position)
    base = convert_pose(*models[robot], scene_origin, scene_rotation)
    if automatic_ax1:
        geometry = ArmGeometry()
        for entity in automatic_ax1:
            other_entities[entity] = {'shapes': geometry.obstacle_shapes(joints[entity][2])}
    obstacles = dict(profile.get('obstacles', {}))
    for entity, geometry in other_entities.items():
        position, orientation = models[entity]
        shapes = geometry.get('shapes')
        if shapes is None:
            shapes = {entity: geometry}
        for shape_name, shape in shapes.items():
            key = entity if shape_name == entity else f'{entity}/{shape_name}'
            if key in obstacles:
                raise ValueError(f'Duplicate runtime obstacle: {key}')
            local_position = np.array(shape['position'], dtype=float)
            local_orientation = Rotation.from_quat(shape['orientation'])
            obstacles[key] = convert_pose(position + orientation.apply(local_position),
                                          orientation * local_orientation, scene_origin, scene_rotation)
            obstacles[key]['size_xyz_m'] = shape['size_xyz_m']
    request = {key: deepcopy(value) for key, value in profile.items()
               if key not in ('world_file', 'map_info_file', 'scene_entities', 'contact_model',
                              'use_live_candidate', 'candidate_geometry_draft_file', 'active_robots',
                              'required_stops', 'simulation_manifest', 'automatic_box_path')}
    request.update(frame_id=frame, base_pose=base, base_anchor=base_anchor,
                   start_positions=joints[robot][2], obstacles=obstacles, target_stamp_ns=scene[0],
                   warehouse_scene={'world_file': world_file, 'map_info_file': map_file,
                                    'contact_model': contact_model,
                                    'dynamic_models': {name: convert_pose(*models[name], origin, rotation)
                                                       for name in sorted(dynamic)},
                                    'simulation_manifest': simulation},
                   scene_capture={'gazebo_stamp_ns': scene[0], 'joint_stamp_ns': joints[robot][0],
                                  'robot_id': robot, 'world_sha256': digest})
    if map_pose_of_frame is not None:
        request['map_pose_of_scene_frame'] = map_pose_of_frame
    if peer_robot:
        request['peer_anchor'] = dict(convert_pose(*models[peer_robot], origin, rotation), frame_id='map',
                                      robot_id=peer_robot)
    if candidate is not None:
        snapshot, current, identifier = candidate
        request.update(candidate_snapshot=message_to_ordereddict(snapshot), candidate_id=identifier,
                       scene_revision=current.scene_revision,
                       constraint_version=current.constraint_version,
                       target_stamp_ns=current.meta.header.stamp.sec * 10**9 + current.meta.header.stamp.nanosec)
    if draft is not None:
        request.update(candidate_geometry_draft=draft, target_stamp_ns=draft['stamp_ns'])
    if dimensions is not None:
        workpiece = convert_pose(*models[contact_model], scene_origin, scene_rotation)
        request.update(box_path(generated, dimensions, profile['execution']['operation'], workpiece))
    return request


def at_intake_stops(models, stops, origin, rotation):
    for robot, stop in stops.items():
        robot_pose = models.get(robot)
        if robot_pose is None:
            return False
        position, orientation = robot_pose
        xy = (rotation.apply(position) + origin)[:2]
        yaw = (rotation * orientation).as_euler('xyz')[2]
        angle = math.remainder(yaw - stop['yaw'], math.tau)
        if (math.dist(xy, (stop['x'], stop['y'])) > stop.get('position_tolerance_m', .10)
                or abs(angle) > stop.get('yaw_tolerance_rad', .10)):
            return False
    return True


def bind_intake_capture(profile, descriptor, step, operation):
    assignments = list(descriptor['assignment_record'].values())
    matching = [row for row in descriptor['handoff_steps'] if row['step'] == step]
    if len(assignments) != 1 or len(matching) != 1:
        raise ValueError('Expected one intake task and one matching handoff step')
    pair, row = assignments[0], matching[0]
    required = {
        'robot_id': pair['manipulator_robot_id'],
        'peer_robot_id': pair['transporter_robot_id'],
        'contact_model': profile.get('contact_model', pair['object_id']),
        'frame_id': row['target_frames'][operation],
        'execution': {'execution_id': row['execution_ids'][operation], 'operation': operation,
                      'object_id': pair['object_id']},
    }
    phase = 'source' if step == 'load_pick_and_stow' else 'destination'
    if phase in descriptor.get('stop_locations', {}):
        poses = descriptor['stop_locations'][phase]['stop_poses']
        required['required_stops'] = {pair['manipulator_robot_id']: poses['MANIPULATOR'],
                                      pair['transporter_robot_id']: poses['TRANSPORTER']}
    if any(key in profile and profile[key] != value for key, value in required.items()):
        raise ValueError('Scene profile disagrees with the intake execution or robot pair')
    return {**profile, **required}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--timeout', type=float, default=20.)
    parser.add_argument('--session-file', type=Path)
    parser.add_argument('--keystore', type=Path)
    parser.add_argument('--enclave', default='/ax/gazebo_plant')
    parser.add_argument('--task', type=Path, help='Bind this capture to an intake handoff descriptor')
    parser.add_argument('--step', choices=('load_pick_and_stow', 'unload_place'))
    parser.add_argument('--operation', choices=('PICK', 'PLACE'))
    parser.add_argument('--output-dir', type=Path, help='Save a named capture for the intake assembler')
    parser.add_argument('--simulation-manifest', type=Path, help='Use the A1 manifest for staged stock samples')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    if args.keystore and not args.session_file:
        parser.error('--keystore requires the isolated --session-file')
    session = None
    if args.session_file:
        from gazebo_session_environment import use_session

        session = use_session(args.session_file, keystore=args.keystore,
                              enclave=args.enclave if args.keystore else None)
    data = json.loads(args.profile.read_text(encoding='utf-8'))
    if args.simulation_manifest:
        data['simulation_manifest'] = json.loads(args.simulation_manifest.read_text(encoding='utf-8'))
    elif session is not None and 'simulation_manifest' not in data:
        from gazebo_session_environment import session_simulation_manifest

        manifest = session_simulation_manifest(args.session_file, session)
        if manifest is not None:
            data['simulation_manifest'] = manifest
        elif 'receipt_sample_count:=2' in session.get('command', ()):
            parser.error('Use --simulation-manifest for a two-box session without a matching launch record')
    if any((args.task, args.step, args.operation)):
        if not all((args.task, args.step, args.operation)):
            parser.error('--task, --step and --operation must be used together')
        data = bind_intake_capture(data, json.loads(args.task.read_text(encoding='utf-8')),
                                   args.step, args.operation)
    if session is not None and 'active_robots' not in data:
        default = 'robot_1,robot_2,robot_3,robot_4'
        active = next((value.split(':=', 1)[1] for value in reversed(session.get('command', []))
                       if value.startswith('robot_ids:=')), default)
        data['active_robots'] = active.split(',')
    if args.output_dir and not all((args.task, args.step, args.operation)):
        parser.error('--output-dir requires an intake task, handoff step and operation')
    captured = capture(data, args.timeout)
    if args.output_dir is None:
        print(json.dumps(captured, indent=2, allow_nan=False))
    else:
        args.output_dir.mkdir(parents=True, exist_ok=True)
        manifest = captured['warehouse_scene'].get('simulation_manifest')
        fixture = manifest.get('receipt_fixture', {}) if manifest is not None else {}
        if 'sample_fit_medium_02' in fixture.get('objects', {}):
            raw = Path(manifest['world']).read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            if digest != fixture['staged_world_sha256']:
                raise ValueError('The staged scene changed during capture')
            archived = args.output_dir.resolve() / f'warehouse-{digest}.sdf'
            try:
                with archived.open('xb') as stream:
                    stream.write(raw)
            except FileExistsError:
                if hashlib.sha256(archived.read_bytes()).hexdigest() != digest:
                    raise ValueError('An archived warehouse differs from the captured scene')
            manifest['world'] = str(archived)
        path = args.output_dir / f'{args.step}-{args.operation.lower()}.json'
        with path.open('x', encoding='utf-8') as stream:
            json.dump(captured, stream, indent=2, allow_nan=False)
            stream.write('\n')
        print(path)


if __name__ == '__main__':
    main()
