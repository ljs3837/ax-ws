"""Run one or two physical robot pairs in a shared Gazebo world with an independent K0 capture."""
import argparse
from collections import deque
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import socket
import sqlite3
import subprocess
import sys
import time
from uuid import UUID, uuid4

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

import rclpy
from action_msgs.msg import GoalStatusArray
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.extend([str(ROOT / 'tools/tests'), str(ROOT / 'src/ax_control/scripts')])

from check_w4_gazebo_recovery import stop_group, wait_for_static_costmap
from generate_b3_regions import T_WORLD_MAP, write_gazebo_bundle
import ros_test_domain
from arm_geometry import ARM_JOINTS, ArmGeometry
from ax_fleet_manager import group_model as gm
from ax_fleet_manager.task_store import TaskStore
from ax_interfaces.action import ExecuteLocalTask, ManipulateObject
from ax_interfaces.srv import RegisterTask
from ax_interfaces.msg import ActuationState, GroupTaskList, LoadState, SafetyState, ToolHoldState
from ax_safety.b4.b4_risk_node import minimum_sector
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Path as NavigationPath
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from docked_handoff import BOX_CENTER_HEIGHT_M, SHELF_WIDTH_M, TRAVEL
from check_tool_attach import BOX_BELOW_TCP_M, BOX_SIZE_M, spawn_box
from check_k0_observations import compare, d1_expectations


STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WORLD_MAP_X = -T_WORLD_MAP[0]
ROBOTS = ('robot_1', 'robot_2')
TASK_TOPIC = '/ax/dev/team_sim/fleet_tasks'
CARGO = 'team_transport_box'
TRANSPORT_SHIFT = .90
INITIAL = {'robot_1': (-20.1, -3.25, .39), 'robot_2': (-20.1, -2.08, .27)}
PAIRS = (ROBOTS, ('robot_3', 'robot_4'))
BOXES = (CARGO, CARGO + '_b')
EXTRA_INITIAL = {'robot_3': (-15.8, -3.25, .39), 'robot_4': (-15.8, -2.08, .27)}
# Near the registered source stops: the first D2 leg is a real approach.
WAREHOUSE_INITIAL = {'robot_1': (.77, -3.65, .39), 'robot_2': (-.5, -3.65, .27),
                     'robot_3': (-3.15, -1.9, .39), 'robot_4': (-1.88, -1.9, .27)}
WAREHOUSE_YAW = {'robot_1': math.pi / 2, 'robot_2': math.pi / 2, 'robot_3': -math.pi / 2, 'robot_4': -math.pi / 2}
STAND = [2.961905, -.503652, .798682, -.295030, 0.0]


def dump(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')
    return path


def prepare_inputs(output, first, second, deck_offset, source_targets, report, pose_stamp=None,
                   *, pair_index=0, distance=TRANSPORT_SHIFT):
    robots = PAIRS[pair_index]
    box = BOXES[pair_index]
    suffix = '' if not pair_index else '_b'
    output.mkdir(exist_ok=True)
    arm = ArmGeometry()
    origin, orientation = first
    cargo_base, cargo_rotation = second

    def tcp(joints):
        return arm.frames(joints)['epick_tcp']

    normal = tcp(TRAVEL)[:3, 2]
    # From AX1's side of the cargo deck. The whole cube must fit after release.
    cargo_local = np.array([0.0, -.20, BOX_SIZE_M / 2 + BOX_BELOW_TCP_M + .002])
    cage = np.array(deck_offset) + cargo_local
    cargo_world = cargo_base + cargo_rotation.apply(cage)
    target = orientation.inv().apply(cargo_world - origin)
    lower, upper = (np.array(v)[:4] for v in zip(*(arm.limits[name] for name in ARM_JOINTS)))

    def solve(goal, seed):
        def error(q):
            frame = tcp([*q, 0.0])
            return np.r_[frame[:3, 3] - goal, frame[:3, 2] - normal]
        solution = least_squares(error, seed, bounds=(lower, upper), max_nfev=130)
        if np.linalg.norm(solution.fun) > .003:
            raise RuntimeError(f'No screened fixture pose for cargo deck point {goal.tolist()}')
        return solution.x.tolist() + [0.0]

    deck = solve(target, [.39, -1.12, .84, .28])
    unload_offset = np.array([0., 0., .012])
    unload_deck = solve(target + unload_offset, deck[:4])
    release_height = .035
    release = solve(target + [0, 0, release_height], deck[:4])
    high_z = target[2] + .58
    outside = solve([target[0], .49, high_z], [.77, .4, -.12, -.3])
    above = solve([target[0], target[1], high_z], [.39, -.48, .77, -.28])
    halfway = solve(target + [0, 0, .29], [.39, -.8, .72, .08])
    deck_entry = [outside, above, halfway]
    deck_exit = [halfway, above, outside]
    stand_up = solve(tcp(STAND)[:3, 3] + [0, 0, .12], STAND[:4])
    stand_release = solve(tcp(STAND)[:3, 3] + [0, 0, .035], STAND[:4])
    segments = ((TRAVEL, STAND), (STAND, stand_up), (stand_up, TRAVEL), (TRAVEL, outside),
                (outside, above), (above, halfway), (halfway, unload_deck), (halfway, release),
                (release, TRAVEL), (stand_up, stand_release), (stand_release, TRAVEL))
    screening = [arm.screen_path(a, b) for a, b in segments]
    report['arm_self_collision_screen'] = screening
    if not all(s['allowed'] for s in screening):
        raise RuntimeError('Fixture arm path failed the URDF self-collision screen')
    source_world = origin + orientation.apply(tcp(STAND)[:3, 3])
    dest_world = source_world + [distance, 0.0, 0.0]
    receiver = dest_world + [-.04, -.16, 0.]
    for name, point, width, depth in (
        ('issue125_pick_stand', source_world, .26, .26),
        ('issue125_place_stand', receiver, .70, .60),
    ):
        # Isolated handoff fixture: a raised shelf at the box support plane and outside the wheel path.
        top = float(point[2] - BOX_BELOW_TCP_M - BOX_SIZE_M / 2 - .002)
        spawn_box(name + suffix, [float(point[0]), float(point[1]), top - .02], [width, depth, .04], True)
    spawn_box(box, [float(source_world[0]), float(source_world[1]),
                     float(source_world[2] - BOX_BELOW_TCP_M)], [BOX_SIZE_M] * 3, False, mass=.25)

    def map_point(point):
        return (point + [WORLD_MAP_X, 0, 0]).tolist()

    def entry(operation, frame_id, point, q, path):
        limits = np.array([.24, .31, .31, .43, .43])
        elapsed = 250
        points = [dict(time_ms=elapsed, positions=list(q), velocities=[0.] * 5)]
        for goal in path:
            elapsed += max(1600, int(1500 * np.max(np.abs(np.array(goal) - q) / limits)))
            points.append(dict(time_ms=elapsed, positions=list(goal), velocities=[0.] * 5))
            q = goal
        points.append(dict(time_ms=elapsed + 1800, positions=list(q), velocities=[0.] * 5))
        return dict(object_id=box, operation=operation, joint_names=ARM_JOINTS,
                    target=dict(frame_id=frame_id, position=list(point), orientation=[0, 0, 0, 1]),
                    start_positions=points[0]['positions'], points=points)

    root_id, task_id = 'exec-' + str(uuid4()), 'task-' + str(uuid4())
    cargo_frame = robots[1] + '/cargo_link'
    candidates = (
        ('load_pick_and_stow', 'PICK_AND_STOW', (
            entry('PICK', 'map', map_point(source_world), TRAVEL, [STAND]),
            entry('PLACE', cargo_frame, cargo_local + [0, 0, release_height], STAND,
                  [stand_up, TRAVEL, *deck_entry, release]),
        )),
        ('unload_place', 'UNLOAD_AND_PLACE', (
            entry('PICK', cargo_frame, cargo_local + unload_offset, TRAVEL, [*deck_entry, unload_deck]),
            entry('PLACE', 'map', map_point(dest_world + [0, 0, .035]), unload_deck,
                  [*deck_exit, TRAVEL, stand_up, stand_release]),
        )),
    )
    trajectories, goal_inputs = {}, {}
    children = []
    stamp = {} if pose_stamp is None else {'sec': pose_stamp.sec, 'nanosec': pose_stamp.nanosec}
    for step, operation, entries in candidates:
        parent = gm.make_execution_id(root_id, step, operation, 0)
        inputs = {'budgets': []}
        for row in entries:
            child = gm.make_execution_id(root_id, step, row['operation'], 0)
            trajectories[child] = row
            children.append(child)
            obj = row['target']
            inputs[row['operation'].lower() + '_pose'] = {
                'header': {'frame_id': obj['frame_id'], 'stamp': stamp},
                'pose': {'position': dict(zip('xyz', obj['position'])), 'orientation': {'w': 1.0}},
            }
            inputs['budgets'].append(dict(budget_grant_id='budget-' + str(uuid4()),
                                           kind='GRASP_ATTEMPT', granted_attempts=1,
                                           time_budget_s=90.0, allowed_execution_ids=[child]))
        goal_inputs[parent] = inputs
    rest = dump(output / 'arm-profile.json', {robots[0]: {'approved': True, 'names': ARM_JOINTS,
                                                        'positions': TRAVEL, 'tolerance': .02}})
    paths = dump(output / 'trajectories.json', {'approved': True, 'executions': trajectories})
    goals = dump(output / 'a3-inputs.json', goal_inputs)
    cargo = dump(output / 'cargo.json', {box: [BOX_SIZE_M] * 3})
    sample = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    task = sample['tasks'][pair_index]
    task.update(team_id=f'team_{125 + pair_index}', task_id=task_id, object_id=box,
                root_execution_id=root_id, source_transfer_id='xfer-' + str(uuid4()),
                destination_transfer_id='xfer-' + str(uuid4()), input_source_id='issue125_fixture')
    sample['tasks'] = [task]
    sample['assignments'] = {task_id: dict(assignment_id='asg-' + str(uuid4()), assignment_generation=1,
                                          manipulator_robot_id=robots[0], transporter_robot_id=robots[1])}
    for shift, side in ((0., 'source'), (distance, 'destination')):
        location = sample['catalog']['locations'][task[side + '_location_id']]
        location['wait_location_id'] = ''
        location['stop_poses'] = {
            role: {'x': float(point[0] + shift), 'y': float(point[1]), 'yaw': float(point[2])}
            for role, point in zip(('MANIPULATOR', 'TRANSPORTER'), source_targets)
        }
        location['pose'] = location['stop_poses']['MANIPULATOR'].copy()
    fixture = dump(output / 'd2-fixture.json', sample)
    box_destination = receiver - [0.0, 0.0, BOX_BELOW_TCP_M]
    placement = dump(output / 'placement.json', dict(approved=True, world='ax_test', map_revision=3,
        locations={task['destination_location_id']: dict(location_revision=task['destination_location_revision'],
            bounds_xyz=[[float(point-margin), float(point+margin)] for point, margin in
                        zip(box_destination, (.27, .22, .035))])}))
    report.update(task_id=task_id, root_execution_id=root_id, c4_execution_ids=children,
                  fixture_geometry=dict(deck=deck, above=above, source_tcp=source_world.tolist(),
                                        destination_tcp=dest_world.tolist(), cargo_tip=cargo_world.tolist()))
    return rest, paths, goals, cargo, fixture, placement


def prepare_warehouse(output, report, *, pair_index=0):
    """Use the registered stops and shelves; arm inputs are added only after each docking."""
    robots, box = PAIRS[pair_index], BOXES[pair_index]
    output.mkdir(exist_ok=True)
    sample = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    root_id, task_id = 'exec-' + str(uuid4()), 'task-' + str(uuid4())
    task = sample['tasks'][pair_index]
    task.update(team_id=f'team_{125 + pair_index}', task_id=task_id, object_id=box, root_execution_id=root_id,
                source_transfer_id='xfer-' + str(uuid4()), destination_transfer_id='xfer-' + str(uuid4()),
                input_source_id='warehouse_fixture')
    sample['tasks'] = [task]
    sample['assignments'] = {task_id: dict(assignment_id='asg-' + str(uuid4()), assignment_generation=1,
                                          manipulator_robot_id=robots[0], transporter_robot_id=robots[1])}
    shelves = {}
    top = BOX_CENTER_HEIGHT_M - BOX_SIZE_M / 2 - .002
    for side in ('source', 'destination'):
        name = task[side + '_location_id']
        pose = sample['catalog']['locations'][name]['pose']
        shelves[name] = [pose['x'] - WORLD_MAP_X, pose['y'], BOX_CENTER_HEIGHT_M]
        spawn_box(f'shelf_{name}', [*shelves[name][:2], top / 2], [SHELF_WIDTH_M, SHELF_WIDTH_M, top], True)
    spawn_box(box, shelves[task['source_location_id']], [BOX_SIZE_M] * 3, False, mass=.25)
    bounds = {name: dict(location_revision=sample['catalog']['locations'][name]['location_revision'],
                         bounds_xyz=[[value - margin, value + margin] for value, margin in
                                     zip(center, (.07, .07, .035))]) for name, center in shelves.items()}
    report.update(task_id=task_id, root_execution_id=root_id, shelves=shelves, object_id=box, robots=robots,
                  c4_execution_ids=[gm.make_execution_id(root_id, step, operation, 0)
                                    for step in ('load_pick_and_stow', 'unload_place')
                                    for operation in ('PICK', 'PLACE')])
    return (dump(output / 'arm-profile.json', {robots[0]: {'approved': True, 'names': ARM_JOINTS,
                                                         'positions': TRAVEL, 'tolerance': .02}}),
            dump(output / 'trajectories.json', {'approved': True, 'executions': {}}),
            dump(output / 'a3-inputs.json', {}), dump(output / 'cargo.json', {box: [BOX_SIZE_M] * 3}),
            dump(output / 'd2-fixture.json', sample),
            dump(output / 'placement.json', dict(approved=True, world='ax_test', map_revision=3, locations=bounds)))


def prepare_intake(output, box_count, pair_count):
    """Start with an empty queue: tasks come only from the Gazebo receipt and from D2 registration."""
    sample = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    locations = sample['catalog']['locations']
    rules = {'station_src': 'station_dst', 'station_src_b': 'station_dst_b'}
    sources = list(rules)[:box_count]
    for name in sources:
        locations[name]['purpose'] = 'RECEIPT'
        locations[name]['location_revision'] += 1
    sample.update(tasks=[], assignments={}, fixture_id='gazebo_receipt_empty_start')
    shelves = {}
    top = BOX_CENTER_HEIGHT_M - BOX_SIZE_M / 2 - .002
    for name in [*sources, *(rules[name] for name in sources)]:
        pose = locations[name]['pose']
        shelves[name] = [pose['x'] - WORLD_MAP_X, pose['y'], BOX_CENTER_HEIGHT_M]
        spawn_box(f'shelf_{name}', [*shelves[name][:2], top / 2], [SHELF_WIDTH_M, SHELF_WIDTH_M, top], True)
    boxes = BOXES[:box_count]
    for box, name in zip(boxes, sources):
        spawn_box(box, shelves[name], [BOX_SIZE_M] * 3, False, mass=.25)
    bounds = {name: dict(location_revision=locations[name]['location_revision'],
                         bounds_xyz=[[value - margin, value + margin] for value, margin in
                                     zip(center, (.07, .07, .035))]) for name, center in shelves.items()}
    zones = {name: [[center[0] + WORLD_MAP_X - .25, center[0] + WORLD_MAP_X + .25],
                    [center[1] - .25, center[1] + .25], [center[2] - .12, center[2] + .12]]
             for name, center in shelves.items() if name in sources}
    receipt = output / 'receipt.yaml'
    receipt.write_text(yaml.safe_dump(dict(simulation_only=True, world='ax_test', map_revision=3, zones=zones, objects={
        box: dict(entity=box, object_class='box_small', size_xyz_m=[BOX_SIZE_M] * 3) for box in boxes})),
        encoding='utf-8')
    intake = dump(output / 'intake.json', dict(catalog=sample['catalog'], receipt=dict(
        receipt_zones=sources, destination_rules={name: rules[name] for name in sources},
        min_identity_confidence=.8, max_observation_age_s=2., team_id='team_125', allow_ground_truth=True)))
    arms = {arm: {'approved': True, 'names': ARM_JOINTS, 'positions': TRAVEL, 'tolerance': .02}
            for arm, _ in PAIRS[:pair_count]}
    files = (dump(output / 'arm-profile.json', arms), dump(output / 'trajectories.json', {'approved': True, 'executions': {}}),
             dump(output / 'a3-inputs.json', {}), dump(output / 'cargo.json', {box: [BOX_SIZE_M] * 3 for box in boxes}),
             dump(output / 'd2-fixture.json', sample),
             dump(output / 'placement.json', dict(approved=True, world='ax_test', map_revision=3, locations=bounds)))
    return files, dict(intake=intake, receipt=receipt, shelves=shelves,
                       assignments=dump(output / 'assignments.json', {}))


def start_agents(output, robots, store, process, model, runtime):
    """Run the real E1 with a loopback model and the authenticated D4 that judges its plans.

    Return a function that starts E1 and D4 again and keeps the model.
    """
    from ax_fleet_manager.dev_fixtures import standard_plan_dicts
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    process('model', str(runtime / 'llama-server'), '-m', str(model), '--host', '127.0.0.1', '--port', str(port),
            '-c', '512', '-t', '2', '--parallel', '1', '--no-webui')
    agent = '/ax/dev/team_sim/agent'

    def start(label, package, executable, enclave, parameters, *remaps):
        file = dump(output / f'{label}.json', {'/**': {'ros__parameters': {'use_sim_time': True, 'team_id': 'team_125',
                                                                           'enable_development_assisted': True,
                                                                           **parameters}}})
        process(label, 'env', f'ROS_SECURITY_ENCLAVE_OVERRIDE={enclave}', 'ros2', 'run', package, executable,
                '--ros-args', '--enclave', enclave, '--params-file', str(file), *remaps)

    def start_both():
        start('d4_agent', 'ax_d4', 'd4_team_advisory', '/ax/team_sim/d4', dict(
            robot_ids=list(robots), tasks_topic=TASK_TOPIC, agent_mode='assisted',
            database=str(output / 'advisory.sqlite'), d3_store=str(output / 'd3.sqlite'), d2_store=str(store)))
        start('e1', 'ax_e1', 'central_planner', '/ax/team_sim/central', dict(
            registered_transfer_steps_json=json.dumps(standard_plan_dicts()), topics_profile='development',
            d4_source_id='d4_team_advisory', model_id=model.name, inference_timeout_s=2.0,
            inference_argv_json=json.dumps([sys.executable, str(ROOT / 'src/ax_e1/local_transfer_order.py'),
                                            '--port', str(port)])),
            *(value for suffix in ('snapshot', 'receive_state', 'decision', 'agent_central/plan',
                                   'agent_central/reasoning_state')
              for value in ('-r', f'/ax/fleet/agent/{suffix}:={agent}/{suffix}')))

    start_both()
    return start_both


STAGGERED_START = '''#!/bin/bash
datagrams() { awk '/^Udp: [0-9]/ {print $2}' /proc/net/snmp; }
(
  flock 9
  sleep 2
  for _ in $(seq 20); do
    before=$(datagrams); sleep 1
    [ $(($(datagrams) - before)) -lt 20000 ] && break
  done
) 9>>"$0.lock"
exec "$@"
'''


class IntakeDesk:
    """Offer each task that D2 queued itself to a free robot pair, and register the return trips."""

    def __init__(self, node, files, pairs, trials, return_trip, agent_order=False):
        # With an agent, no pair is offered until D2 has recorded an order that D4 approved.
        self.waiting_order, self.order = agent_order, None
        self.files, self.pairs, self.trials, self.return_trip = files, pairs, trials, return_trip
        self.client = node.create_client(RegisterTask, '/ax/dev/d2/tasks/register')
        self.known, self.carried_by, self.requests = {}, {}, {}

    def update(self, db, poses):
        states = [json.loads(row[0]) for row in db.execute('SELECT state_json FROM tasks ORDER BY rowid')]
        active = {task['spec']['task_id'] for task in states if task['task_state'] < gm.TASK_COMPLETED}
        if self.waiting_order:
            followers = {task['spec']['task_id']: task['start_after_tasks'] for task in states
                         if task.get('start_after_tasks')}
            if not followers:
                return
            self.waiting_order, self.order = False, dict(
                registered=[task['spec']['task_id'] for task in states], start_after=followers)
        finished = {task['spec']['task_id'] for task in states if task['task_state'] == gm.TASK_COMPLETED}
        records = json.loads(self.files['assignments'].read_text(encoding='utf-8'))
        for state in states:
            if not set(state.get('start_after_tasks') or ()) <= finished:
                continue
            spec = state['spec']
            task_id, box = spec['task_id'], spec['object_id']
            if task_id in self.known:
                continue
            busy = {self.known[other]['robots'] for other in active if other in self.known}
            if box not in poses:
                continue
            # The nearest free pair, so that two pairs do not cross on their way to the shelves.
            pair = self.carried_by.get(box) or min(
                (pair for pair in self.pairs if pair not in busy), default=None,
                key=lambda pair: sum(math.dist(poses[robot][0][:2], poses[box][0][:2]) for robot in pair))
            if pair is None or pair in busy:
                continue
            self.carried_by[box] = pair
            trial = dict(task_id=task_id, object_id=box, robots=pair, shelves=self.files['shelves'], task_progress=[],
                         root_execution_id=spec['root_execution_id'], input_source_id=spec['input_source_id'],
                         object_initial_world=poses[box][0].tolist(),
                         c4_execution_ids=[gm.make_execution_id(spec['root_execution_id'], step, operation, 0)
                                           for step in ('load_pick_and_stow', 'unload_place')
                                           for operation in ('PICK', 'PLACE')])
            self.known[task_id] = trial
            self.trials.append(trial)
            records[task_id] = dict({key: spec[key] for key in ('root_execution_id', 'task_revision', 'map_revision',
                                                                'object_id')},
                                    manipulator_robot_id=pair[0], transporter_robot_id=pair[1])
            os.replace(dump(self.files['assignments'].with_suffix('.tmp'), records), self.files['assignments'])

    def completed(self, trial, state):
        spec, box = state['spec'], trial['object_id']
        if not self.return_trip or not spec['input_source_id'].startswith('d2_receipt:') or box in self.requests:
            return
        self.requests[box] = self.client.call_async(RegisterTask.Request(
            request_id='return-' + str(uuid4()), object_id=box, source_location_id=spec['destination_location_id'],
            destination_location_id=spec['source_location_id']))

    def registrations_accepted(self):
        for box, request in self.requests.items():
            if request.done() and not request.result().accepted:
                raise RuntimeError(f'D2 rejected the return of {box}: {request.result().reason_code}')
        return all(request.done() for request in self.requests.values())


class DockedPlanner:
    """Plan each arm step from the poses at which D2 has locked the two stopped robots."""

    def __init__(self, output, paths, goals, poses, lookup, clock):
        self.output, self.paths, self.goals = output, paths, goals
        self.poses, self.lookup, self.clock = poses, lookup, clock
        self.running, self.done = {}, set()

    def update(self, state, trial):
        for step, shelf in (('load_pick_and_stow', 'source'), ('unload_place', 'destination')):
            key = state['spec']['root_execution_id'], step
            if key in self.done:
                continue
            if key in self.running:
                self._collect(key, trial)
            elif (state['task_state'] == gm.TASK_RUNNING and state['transfer_state'] == gm.TRANSFER_LOCKED
                    and state['steps'][step]['status'] == 'PENDING'
                    and state['transfer_id'] == state['spec'][shelf + '_transfer_id']):
                self._start(key, state, trial, trial['shelves'][state['spec'][shelf + '_location_id']])

    def _start(self, key, state, trial, shelf):
        root_id, step = key
        arm, carrier = trial['robots']

        def values(position, rotation):
            return dict(position=np.asarray(position, float).tolist(), orientation=rotation.as_quat().tolist())

        def anchor(robot, **extra):
            item = self.lookup('map', robot + '/base_link')
            p, q = item.translation, item.rotation
            return dict(frame_id='map', position=[p.x, p.y, p.z], orientation=[q.x, q.y, q.z, q.w], **extra)

        cargo = self.lookup(carrier + '/base_link', carrier + '/cargo_link').translation
        stamp = self.clock().to_msg()
        request = dict(step=step, base=values(*self.poses[arm]), peer=values(*self.poses[carrier]),
                       cargo_offset=[cargo.x, cargo.y, cargo.z], box_size=BOX_SIZE_M,
                       box_below_tcp=BOX_BELOW_TCP_M, shelf_box_center=shelf,
                       box=self.poses[trial['object_id']][0].tolist(), object_id=trial['object_id'],
                       executions={operation: gm.make_execution_id(root_id, step, operation, 0)
                                   for operation in ('PICK', 'PLACE')},
                       world_to_map=[WORLD_MAP_X, 0., 0.], stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec),
                       base_anchor=anchor(arm), peer_anchor=anchor(carrier, robot_id=carrier))
        name = f'plan-{step}-{root_id[-8:]}'
        source, result = self.output / f'{name}-request.json', self.output / f'{name}.json'
        dump(source, request)
        with (self.output / f'{name}.log').open('w') as log:
            runner = subprocess.Popen([sys.executable, str(ROOT / 'tools/docked_handoff.py'), str(source),
                                       str(result)], stdout=log, stderr=log,
                                      env={**os.environ, 'OPENBLAS_NUM_THREADS': '1'})
        self.running[key] = runner, result, time.monotonic(), request

    def _collect(self, key, trial):
        runner, result, started, request = self.running[key]
        if runner.poll() is None:
            return
        if runner.returncode:
            raise RuntimeError(f'No arm path after docking for {key[1]}: see {result.with_suffix(".log")}')
        plan = json.loads(result.read_text(encoding='utf-8'))
        root_id, step = key
        parent = gm.make_execution_id(root_id, step,
                                      'PICK_AND_STOW' if step == 'load_pick_and_stow' else 'UNLOAD_AND_PLACE', 0)
        # C4 reads the trajectory first; D2 sends the goal only when both files agree.
        self._merge(self.paths, 'executions', plan['executions'])
        self._merge(self.goals, None, {parent: dict(plan['a3_input'], budgets=[
            dict(budget_grant_id='budget-' + str(uuid4()), kind='GRASP_ATTEMPT', granted_attempts=1,
                 time_budget_s=90.0, allowed_execution_ids=[child]) for child in request['executions'].values()])})
        del self.running[key]
        self.done.add(key)
        trial.setdefault('docked_plans', []).append(dict(
            step=step, planning_s=round(time.monotonic() - started, 1), base=request['base'], peer=request['peer'],
            screened_segments=plan['screened_segments']))

    @staticmethod
    def _merge(path, key, extra):
        value = json.loads(path.read_text(encoding='utf-8'))
        (value[key] if key else value).update(extra)
        os.replace(dump(path.with_suffix('.tmp'), value), path)

    def close(self):
        for runner, *_ in self.running.values():
            runner.kill()
            runner.wait()


def merge_inputs(output, batches):
    # All participants use one ledger, one catalog and one set of unique execution IDs.
    if len(batches) == 1:
        return batches[0]
    result = []
    for index, files in enumerate(zip(*batches, strict=True)):
        a, b = (json.loads(path.read_text()) for path in files)
        if index == 4:
            a['tasks'].extend(b['tasks'])
            a['assignments'].update(b['assignments'])
            for task in b['tasks']:
                for side in ('source', 'destination'):
                    key = task[side + '_location_id']
                    a['catalog']['locations'][key] = b['catalog']['locations'][key]
        else:
            key = {1: 'executions', 5: 'locations'}.get(index)
            target, extra = (a[key], b[key]) if key else (a, b)
            if target.keys() & extra.keys():
                raise ValueError(f'Duplicate transport inputs in {files[0].name}')
            target.update(extra)
        result.append(dump(output / files[0].name, a))
    return tuple(result)


def run(output, report, stack, pair_count=1, distance=TRANSPORT_SHIFT, warehouse=False,
        intake=False, return_trip=False, agent=None):
    pairs = PAIRS[:pair_count]
    robots = tuple(robot for pair in pairs for robot in pair)
    # An order needs two boxes, also when only one robot pair carries them.
    boxes = BOXES if agent else BOXES[:pair_count]
    initial_positions = INITIAL if pair_count == 1 else {**INITIAL, **EXTRA_INITIAL}
    if warehouse:
        initial_positions = {robot: (x - WORLD_MAP_X, y, z)
                             for robot, (x, y, z) in WAREHOUSE_INITIAL.items() if robot in robots}
    report.update(pair_count=pair_count, **({'warehouse': True} if warehouse else {'distance_m': distance}))
    trials = [report] if pair_count == 1 else [{}, {}]
    if pair_count == 2:
        report['pairs'] = trials
    domain, lock = ros_test_domain.reserve_domain([131, 134, 138])
    stack.callback(ros_test_domain.release, lock)
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f'ax_issue125_{os.getpid()}',
                      ROS_HOME=str(output / 'ros'), RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='SYSTEM_DEFAULT', FASTRTPS_DEFAULT_PROFILES_FILE=str(
                          ROOT / 'src/ax_description/config/fastdds_localhost_4robots.xml'))
    if ros_test_domain.conflicting_nodes(domain, r'^(?!/ax_test_domain_probe$).*', 2):
        raise RuntimeError('The trial domain is occupied')
    report.update(domain=domain, partition=os.environ['GZ_PARTITION'], world='planned/ax_warehouse.world',
                  operating_approval=False, stages=[], simulation_environment={
                      key: os.environ[key] for key in (
                          'AX_SIM_LOW_LOAD_PROFILE', 'AX_SIM_PHYSICS_STEP_MS', 'AX_SIM_CLOCK_MAX_HZ',
                          'AX_SIM_CAMERA_WIDTH', 'AX_SIM_CAMERA_RATE_HZ', 'AX_SIM_LIDAR_RATE_HZ',
                          'AX_SIM_LAZY_CAMERAS', 'GALLIUM_DRIVER') if key in os.environ})
    processes, prefix = {}, ()
    if agent:
        # Every signed participant authenticates with all others. Eight nodes that started together flooded the
        # receive buffers (580,000 lost packets), and some of them never found each other. Start them one by one,
        # each after the discovery traffic of the previous one has faded.
        stagger = output / 'stagger.sh'
        stagger.write_text(STAGGERED_START, encoding='utf-8')
        stagger.chmod(0o755)
        prefix = '--launch-prefix', str(stagger)

    def process(label, *command):
        stream = stack.enter_context((output / f'{label}.log').open('a' if label in ('e1', 'd4_agent') else 'w'))
        if prefix and label not in ('gazebo', 'model'):
            command = prefix[1], *command
        runner = subprocess.Popen(command, stdout=stream, stderr=stream, start_new_session=True)
        stack.callback(stop_group, runner)
        processes[label] = runner
        return runner

    def launch(label, *args):
        return process(label, 'ros2', 'launch', *(prefix if label != 'gazebo' else ()), *args)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as address:
        address.bind(('127.0.0.1', 0))
        port = address.getsockname()[1]
    if agent:
        # Signed participants use direct loopback discovery, as in the team session.
        subprocess.run([sys.executable, str(ROOT / 'tools/provision_team_agent_security.py'), str(output / 'security'),
                        '--robots', *robots, '--gazebo-plant', '--sign'], check=True, stdout=subprocess.DEVNULL)
        os.environ.pop('ROS_DISCOVERY_SERVER', None)
        os.environ.update(ROS_SECURITY_KEYSTORE=str(output / 'security/keystore'), ROS_SECURITY_ENABLE='true',
                          ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_ENCLAVE_OVERRIDE='/ax/gazebo_plant')
    else:
        discovery = process('discovery', 'fast-discovery-server', '-i', '0', '-l', '127.0.0.1', '-p', str(port),
                            '-x', str(ROOT / 'src/ax_description/config/fastdds_discovery_server.xml'))
        time.sleep(.7)
        if discovery.poll() is not None:
            raise RuntimeError('DDS start failed')
        os.environ['ROS_DISCOVERY_SERVER'] = f'127.0.0.1:{port}'

    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    stack.callback(rclpy.try_shutdown)
    node = rclpy.create_node('issue125_transport_coordinator')
    stack.callback(node.destroy_node)
    buffer = Buffer()
    TransformListener(buffer, node)
    gz = GazeboNode()
    latest = {r: {} for r in robots}
    poses, task_state = {}, {}
    arm_feedback = deque(maxlen=600)
    arm_joints = set(ARM_JOINTS)
    arm_status = []
    observed_arm_status = set()

    def observe_arm_feedback(message):
        positions = {name: position if math.isfinite(position) else None
                     for name, position in zip(message.name, message.position) if name in arm_joints}
        velocities = {name: velocity if math.isfinite(velocity) else None
                      for name, velocity in zip(message.name, message.velocity) if name in arm_joints}
        stamp = message.header.stamp
        arm_feedback.append(dict(wall_s=time.monotonic(), clock_ns=node.get_clock().now().nanoseconds,
                                 stamp_ns=stamp.sec * 1_000_000_000 + stamp.nanosec,
                                 positions=positions, velocities=velocities))

    node.create_subscription(JointState, '/ax/robot_1/joint_states', observe_arm_feedback, qos_profile_sensor_data)

    def observe_arm_status(message):
        for status in message.status_list:
            goal_id = bytes(status.goal_info.goal_id.uuid).hex()
            key = goal_id, status.status
            if key not in observed_arm_status:
                observed_arm_status.add(key)
                arm_status.append(dict(goal_id=goal_id, status=status.status, wall_s=time.monotonic(),
                                       clock_ns=node.get_clock().now().nanoseconds))

    node.create_subscription(GoalStatusArray, '/ax/robot_1/arm_controller/follow_joint_trajectory/_action/status',
                             observe_arm_status, STATE)

    def pose_event(message):
        for item in message.pose:
            if item.name in (*robots, *boxes):
                p, q = item.position, item.orientation
                poses[item.name] = (np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w]))

    for robot in robots:
        topic = f'/ax/{robot}/sim/battery_pose'
        assert gz.subscribe(Pose_V, topic, pose_event)
        stack.callback(gz.unsubscribe, topic)
        for label, msg, suffix, qos in (
            ('odom', Odometry, '/diff_drive_controller/odom', qos_profile_sensor_data),
            ('act', ActuationState, '/safety/actuation_state', STATE),
            ('b4', SafetyState, '/safety/state', STATE),
            ('load', LoadState, '/load/state', STATE),
            ('hold', ToolHoldState, '/manipulation/hold_state', STATE),
        ):
            node.create_subscription(msg, f'/ax/{robot}{suffix}',
                lambda data, k=label, r=robot: latest[r].update({k: data}), qos)
        node.create_subscription(Costmap, f'/ax/{robot}/local_costmap/costmap_raw',
            lambda data, r=robot: latest[r].update(costmap=data), qos_profile_sensor_data)
        node.create_subscription(Costmap, f'/ax/{robot}/global_costmap/costmap_raw',
            lambda data, r=robot: latest[r].update(global_costmap=data), qos_profile_sensor_data)
        node.create_subscription(NavigationPath, f'/ax/{robot}/plan',
            lambda data, r=robot: latest[r].update(path=data), qos_profile_sensor_data)
        for label, suffix in (('nav_cmd', 'nav/cmd_vel'), ('wheel_cmd', 'diff_drive_controller/cmd_vel')):
            node.create_subscription(TwistStamped, f'/ax/{robot}/{suffix}',
                lambda data, k=label, r=robot: latest[r].update({k: data}), qos_profile_sensor_data)
        for side in ('front', 'rear'):
            node.create_subscription(LaserScan, f'/ax/{robot}/sensors/{side}_lidar/scan_filtered',
                lambda data, k=side, r=robot: latest[r].update({k: data}), qos_profile_sensor_data)
    assert gz.subscribe(Pose_V, '/world/ax_test/dynamic_pose/info', pose_event)
    stack.callback(gz.unsubscribe, '/world/ax_test/dynamic_pose/info')
    node.create_subscription(GroupTaskList, TASK_TOPIC, lambda msg: task_state.update(data=msg), STATE)

    def wait(label, predicate, seconds=30):
        # Signed nodes start one by one, so their startup takes longer.
        end = time.monotonic() + seconds * (3 if prefix else 1)
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.035)
            if predicate():
                report['stages'].append(label)
                print(label, flush=True)
                return
            aborted = [name for name, runner in processes.items() if runner.poll() not in (0, None)]
            if aborted:
                raise RuntimeError(f'{label}: process failed: {aborted}')
        raise TimeoutError(label)

    config = ROOT / 'src/ax_description/config'
    limits = yaml.safe_load((config / 'arm_joint_limits.yaml').read_text(encoding='utf-8'))['joint_limits']
    arm_limits = {'arm_joint_names': list(ARM_JOINTS)}
    for dest, src in (('arm_position_min_rad', 'min_position'), ('arm_position_max_rad', 'max_position'),
                      ('arm_max_velocity_rad_s', 'max_velocity'), ('arm_max_acceleration_rad_s2', 'max_acceleration')):
        arm_limits[dest] = [limits[n][src] for n in ARM_JOINTS]
    profiles = {robots[0]: {'/**/a4_safety_gate': {'ros__parameters': {
                    'travel_joint_names': list(ARM_JOINTS), 'travel_joint_positions': TRAVEL,
                    'travel_pose_tolerance_rad': .02}}, '/**/a4_protected_arm_server': {'ros__parameters': arm_limits}},
                robots[1]: {'/**/a4_safety_gate': {'ros__parameters': {'fixed_body_travel_verified': True}}}}
    for arm_robot, carrier in pairs[1:]:
        profiles[arm_robot] = profiles[robots[0]]
        profiles[carrier] = profiles[robots[1]]
    args = []
    for robot, values in profiles.items():
        if os.environ.get('AX_TRANSPORT_STOP_DIAGNOSTICS') == '1':
            values['/**/a4_safety_gate']['ros__parameters']['stop_diagnostics'] = True
        file = output / f'{robot}-a4.yaml'
        file.write_text(yaml.safe_dump(values), encoding='utf-8')
        args.append(f'{robot}={file}')
    ids = 'robot_ids:=' + ','.join(robots)
    regions, policy = write_gazebo_bundle(output, traffic_plan=True)
    launch('gazebo', 'ax_control', 'simulation.launch.py', ids, 'gui:=false', 'safety:=true',
           'safety_enable_simulation_drive:=true', 'safety_operational_permits_verified:=true',
           'safety_require_corridor_permit:=true', 'safety_travel_envelope_verified:=true',
           'safety_enable_simulation_arm:=true', 'safety_arm_operation_verified:=true',
           f'safety_fleet_tasks_topic:={TASK_TOPIC}', 'safety_robot_params_files:=' + ','.join(args))
    wait('Gazebo robots and all A4 nodes ready', lambda: all(r in poses and 'act' in latest[r] for r in robots), 90)
    for manipulator, _ in pairs:
        arm = ActionClient(node, FollowJointTrajectory, f'/ax/{manipulator}/arm_controller/follow_joint_trajectory')
        stack.callback(arm.destroy)
        controller = node.create_client(ListControllers, f'/ax/{manipulator}/controller_manager/list_controllers')
        wait('Travel pose setup services available', lambda: controller.service_is_ready() and arm.server_is_ready(), 35)
        def running():
            check = controller.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(node, check, timeout_sec=.5)
            return check.done() and any(c.name == 'arm_controller' and c.state == 'active' for c in check.result().controller)
        wait('AX1 arm controller active', running)
        if any(latest[r]['act'].drive_allowed for r in robots):
            raise RuntimeError('Fixture setup requires locked drive')
        point = JointTrajectoryPoint(positions=TRAVEL)
        point.time_from_start.sec = 8
        trajectory = FollowJointTrajectory.Goal()
        trajectory.trajectory.joint_names = list(ARM_JOINTS)
        trajectory.trajectory.points = [point]
        arm_reply = arm.send_goal_async(trajectory)
        wait('AX1 travel pose request acknowledged', arm_reply.done)
        if not arm_reply.result().accepted:
            raise RuntimeError('Travel pose fixture setup was rejected')
        arm_result = arm_reply.result().get_result_async()
        wait('AX1 is tucked for drive', arm_result.done)
        if arm_result.result().status != 4:
            raise RuntimeError('Travel pose fixture did not complete')
    for robot, (x, y, z) in initial_positions.items():
        yaw = WAREHOUSE_YAW[robot] if warehouse else 0.
        command = (f'name: "{robot}" position {{x:{x} y:{y} z:{z}}} '
                   f'orientation {{z:{math.sin(yaw / 2)} w:{math.cos(yaw / 2)}}}')
        reply = subprocess.run(['gz', 'service', '-s', '/world/ax_test/set_pose', '--reqtype', 'gz.msgs.Pose',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '4000', '--req', command],
                               check=True, capture_output=True, text=True, timeout=8)
        if 'data: true' not in reply.stdout:
            raise RuntimeError(f'Could not apply the isolated initial pose for {robot}')
        wait(f'{robot} initialized', lambda: math.dist(poses[robot][0][:2], (x, y)) < .05)

    launch('b1', 'ax_perception', 'sensors.launch.py', ids, 'process_cameras:=false')
    initial = ';'.join(f'{r}={poses[r][0][0] + WORLD_MAP_X},{poses[r][0][1]},{poses[r][1].as_euler("xyz")[2]}'
                       for r in robots)
    b2_ready = output / 'b2_ready.json'
    map_yaml = ROOT / 'src/ax_localization/maps/ax_warehouse/map.yaml'
    launch('b2', 'ax_localization', 'localization.launch.py', ids, f'initial_poses:={initial}',
           f'map:={map_yaml}', f'startup_report:={b2_ready}', 'startup_timeout:=100.0', 'scan:=auto')
    wait('Both B2 localization nodes active', lambda: b2_ready.is_file() and
         json.loads(b2_ready.read_text(encoding='utf-8'))['status'] == 'active', 110)
    launch('nav2', 'ax_navigation', 'navigation.launch.py', ids, 'handoff_segment:=' + ('false' if warehouse else 'true'))
    for robot in robots:
        base = f'/ax/{robot}/lifecycle_manager_navigation'
        life = node.create_client(ManageLifecycleNodes, base + '/manage_nodes')
        state = node.create_client(Trigger, base + '/is_active')
        managed = [node.create_client(GetState, f'/ax/{robot}/{name}/get_state') for name in
                   ('controller_server', 'planner_server', 'bt_navigator')]
        wait(f'{robot} Nav2 lifecycle discovered', lambda: life.service_is_ready() and state.service_is_ready()
             and all(client.service_is_ready() for client in managed), 40)
        for _ in range(8):
            pending = state.call_async(Trigger.Request())
            try:
                wait(f'{robot} Nav2 status callback ready', pending.done, 2)
                break
            except TimeoutError:
                state.remove_pending_request(pending)
        else:
            raise RuntimeError(f'{robot} Nav2 lifecycle did not answer status')
        request = life.call_async(ManageLifecycleNodes.Request(command=0))
        wait(f'{robot} Nav2 lifecycle active', request.done, 70)
        if not request.result().success:
            raise RuntimeError(f'{robot} Nav2 activation failed')
        wait_for_static_costmap(node, f'/ax/{robot}', wait)

    def lookup(frame, child):
        try:
            return buffer.lookup_transform(frame, child, rclpy.time.Time()).transform
        except TransformException:
            return None

    wait('Live map poses and cargo transforms available',
         lambda: all(lookup('map', r + '/base_link') for r in robots)
         and all(lookup(r + '/base_link', r + '/cargo_link') for _, r in pairs))
    batches, desk_files = [], None
    if intake:
        files, desk_files = prepare_intake(output, len(boxes), pair_count)
        batches.append(files)
        trials = report['tasks'] = []
    for i, (manipulator, carrier) in enumerate(() if intake else pairs):
        if warehouse:
            batches.append(prepare_warehouse(output if pair_count == 1 else output / f'pair_{i+1}',
                                             trials[i], pair_index=i))
            continue
        cargo_tf = lookup(carrier + '/base_link', carrier + '/cargo_link').translation
        first_targets = []
        for r in (manipulator, carrier):
            transform = lookup('map', r + '/base_link')
            t, q = transform.translation, transform.rotation
            first_targets.append((t.x, t.y, Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]))
        batches.append(prepare_inputs(
            output if pair_count == 1 else output / f'pair_{i+1}', poses[manipulator], poses[carrier],
            (cargo_tf.x, cargo_tf.y, cargo_tf.z), first_targets, trials[i],
            node.get_clock().now().to_msg(), pair_index=i, distance=distance))
    rest, paths, goals, cargo, fixture, placement = merge_inputs(output, batches)
    wait('Pick objects visible in Gazebo', lambda: all(box in poses for box in boxes))
    for trial, pair, box in zip(trials, pairs, boxes):
        trial.update(object_initial_world=poses[box][0].tolist(), robots=pair, object_id=box)
    store = output / 'd2.sqlite'
    TaskStore(store).close()
    # Docked paths take about 65 s of simulated time per step; A3 accepts at most 120 s of wall time.
    manipulation_timeout = 115.0 if warehouse else 95.0
    planner = DockedPlanner(output, paths, goals, poses, lookup, node.get_clock().now) if warehouse else None
    if planner is not None:
        stack.callback(planner.close)
    docked_team = ('reload_verified_trajectories:=true', 'execute_post_contact:=true') if warehouse else ()
    docked_d2 = ('docked_manipulation_inputs:=true', f'intake_trajectories_file:={paths}',
                 'transporter_first_at_destination:=true', 'station_docking:=true', 'navigation_result_timeout_s:=600.0') if warehouse else ()
    task_seconds = (1500 if warehouse else 550) * (2 if return_trip else 1) * (2 if agent else 1)
    if intake:
        docked_d2 += (f'intake_file:={desk_files["intake"]}', f'intake_assignments_file:={desk_files["assignments"]}')
    if agent:
        docked_d2 += ('assisted_agent_root:=/ax/dev/team_sim/agent', 'assisted_d4_source:=d4_team_advisory')
    desk = IntakeDesk(node, desk_files, pairs, trials, return_trip, bool(agent)) if intake else None
    launch('team', 'ax_task_executor', 'team_handoff.launch.py', ids,
           'robot_models:=' + ','.join(['AX_1', 'AX_2'] * pair_count),
           'retraction_duration_s:=14.0', 'retraction_timeout_s:=25.0',
           f'pick_and_place_timeout_s:={manipulation_timeout}',
           'with_w3:=true', 'with_c4:=true', 'enable_pick_and_place:=true', 'enable_handoff_checks:=true',
           f'regions_file:={regions}', f'grant_policy_file:={policy}',
           f'corridor_database:={output / "d3.sqlite"}', f'fleet_tasks_topic:={TASK_TOPIC}',
           f'c4_verified_trajectories_file:={paths}', f'arm_retraction_profiles_file:={rest}',
           f'sim_cargo_geometry_file:={cargo}', 'sim_complete_cargo_geometry:=true',
           f'assignment_d2_store_path:={store}', 'assignment_fleet_source:=d2_dev_mixed:store', *docked_team)
    peers = [ActionClient(node, ExecuteLocalTask, f'/ax/{r}/executor/execute_local_task') for r in robots]
    peers.extend(ActionClient(node, ManipulateObject, f'/ax/{r}/manipulation/execute') for r, _ in pairs)
    for peer in peers:
        stack.callback(peer.destroy)
    wait('Both A3 action servers and the real C4 action server discovered',
         lambda: all(peer.server_is_ready() for peer in peers), 50)
    observations = output / 'k0.jsonl'
    observer = process('k0', sys.executable, str(ROOT / 'tools/check_k0_observations.py'),
                       'capture', str(observations), '--robots', *robots, '--seconds', str(task_seconds + 130))
    wait('Independent K0 stream ready', lambda: observations.is_file(), 10)
    d1_dir = output / 'd1'
    launch('d2', 'ax_fleet_manager', 'd2_live_dev.launch.py', ids, f'store_path:={store}',
           f'manipulation_result_timeout_s:={manipulation_timeout + 5.0}',
           f'd1_store_dir:={d1_dir}', f'live_file:={fixture}', f'output_topic:={TASK_TOPIC}',
           f'a3_goal_inputs_file:={goals}', f'corridor_regions_file:={regions}',
           f'corridor_policy_file:={policy}', f'arm_retraction_profiles_file:={rest}',
           f'sim_placement_file:={placement}', *docked_d2)

    def d2_admitted():
        with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
            exists = all(db.execute('SELECT 1 FROM tasks WHERE task_id = ?', (trial['task_id'],)).fetchone()
                         for trial in trials)
        if not exists and any(line.startswith('[ERROR] [') and 'd2_dev_live' in line
                              for line in (output / 'd2.log').read_text(encoding='utf-8').splitlines()):
            raise RuntimeError('D2 failed during startup. See d2.log.')
        return bool(exists)

    if intake:
        map_info = ROOT / 'src/ax_localization/maps/ax_warehouse/map_info.yaml'
        receipt = process('receipt', 'ros2', 'run', 'ax_fleet_manager', 'd2_gazebo_receipt', '--ros-args',
                          '-p', 'use_sim_time:=true', '-p', f'profile:={desk_files["receipt"]}',
                          '-p', f'intake_file:={desk_files["intake"]}', '-p', f'map_info:={map_info}')

        def received():
            with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
                desk.update(db, poses)
                count, = db.execute('SELECT COUNT(*) FROM tasks').fetchone()
            return count == len(boxes)

        wait('D2 queued one task for each box seen on an intake shelf', received, 60)
        # A returned box must not start the same outbound task again.
        del processes['receipt']
        stop_group(receipt)
        if agent:
            restart_agents = start_agents(output, robots, store, process, *agent)

            def ordered():
                with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
                    desk.update(db, poses)
                return desk.order is not None

            for attempt in range(3):
                try:
                    wait('D2 recorded the order chosen by E1 and approved by D4', ordered, 90 if attempt == 2 else 30)
                    break
                except TimeoutError:
                    if attempt == 2:
                        raise
                    # In w40 D4 approved every plan and D2 recorded none. The robots stand still until the order
                    # is recorded, so both agents can join again as new participants.
                    report['stages'].append('E1 and D4 started again because D2 has no order')
                    print(report['stages'][-1], flush=True)
                    for label in ('e1', 'd4_agent'):
                        stop_group(processes.pop(label))
                    restart_agents()
            report['agent_order'] = desk.order
    else:
        wait('D2 admitted the physical transport fixture', d2_admitted, 45)
    last_message = {}
    last_read = 0.
    drive_trace = []
    for trial in trials:
        trial['task_progress'] = []

    def observe_task():
        nonlocal last_read
        wall = time.monotonic()
        if wall - last_read < .4:
            return False
        last_read = wall
        with sqlite3.connect(store.as_uri()+'?mode=ro', uri=True, timeout=.1) as db:
            if desk is not None:
                desk.update(db, poses)
            completed = [observe_one(db, trial, wall) for trial in trials]
            if desk is not None and not desk.registrations_accepted():
                return False
            return all(completed) and len(trials) >= len(boxes) * (2 if return_trip else 1)

    def observe_one(db, trial, wall):
        progress = trial['task_progress']
        task_id = trial['task_id']
        row = db.execute('SELECT state_json FROM tasks WHERE task_id=?', (task_id,)).fetchone()
        if not row:
            return False
        state = json.loads(row[0])
        phase = state['task_state']
        if planner is not None:
            planner.update(state, trial)
        steps = {key: (value['status'], value.get('goal_uuid'), value.get('error_code'))
                 for key, value in state['steps'].items()}
        current = (phase, state.get('transfer_state'), state.get('inhibit'), steps)
        if current != last_message.get(task_id):
            trial['last_task'] = state
            progress.append(dict(wall_s=wall, state=phase, transfer=state['transfer_state'],
                                 inhibit=state['inhibit'], positions={k: v[0].tolist() for k, v in poses.items()},
                                 steps={key: value[0] for key, value in steps.items() if value[0] != 'PENDING'}))
            print(task_id, phase, state.get('transfer_state'), state.get('inhibit'),
                  {key: value[0] for key, value in steps.items() if value[0] != 'PENDING'}, flush=True)
            last_message[task_id] = current
        if phase == gm.TASK_RUNNING and state['transfer_state'] == gm.TRANSFER_UNLOCKED:
            trace = {'wall_s': wall, 'task_id': task_id}
            for robot, values in latest.items():
                if 'b4' not in values or 'act' not in values:
                    continue
                risk, act = values['b4'], values['act']
                trace[robot] = dict(reason=risk.reason_code, allow_rotate=risk.allow_rotate,
                    blocks=list(act.block_reasons), actual_motion=[act.linear_speed, act.angular_speed],
                    xyz=poses[robot][0].tolist(), yaw=poses[robot][1].as_euler('xyz')[2])
                for key, frame in (('map_estimate', 'map'), ('odom_estimate', robot + '/odom')):
                    estimate = lookup(frame, robot + '/base_link')
                    if estimate:
                        q = estimate.rotation
                        trace[robot][key] = [estimate.translation.x, estimate.translation.y,
                                             2 * math.atan2(q.z, q.w)]
                for side in ('front', 'rear'):
                    if side in values:
                        trace[robot][side] = minimum_sector(values[side], 0., math.radians(30))
                for key in ('nav_cmd', 'wheel_cmd'):
                    if key in values:
                        cmd = values[key].twist
                        trace[robot][key] = [cmd.linear.x, cmd.angular.z]
            drive_trace.append(trace)
        if phase in (gm.TASK_FAILED, gm.TASK_CANCELED) or state.get('inhibit'):
            raise RuntimeError(f'D2 route fault: {phase}, {state.get("inhibit")}, {steps}')
        if phase == gm.TASK_COMPLETED and 'object_final_world' not in trial:
            trial['object_final_world'] = poses[trial['object_id']][0].tolist()
            if desk is not None:
                desk.completed(trial, state)
        return phase == gm.TASK_COMPLETED

    try:
        wait('D2 completed one end-to-end Gazebo transport', observe_task, task_seconds)
        wait('Final observations delivered', lambda: time.monotonic() - last_read >= .5, 2)
    finally:
        report['last_inputs'] = {r: dict(
            drive=data['act'].drive_allowed, arm=data['act'].arm_allowed, blocks=list(data['act'].block_reasons),
            b4=data['b4'].reason_code if 'b4' in data else None,
            load=data['load'].state if 'load' in data else None,
            hold=data['hold'].state if 'hold' in data else None,
        ) for r, data in latest.items() if 'act' in data}
        report['last_poses'] = {k: v[0].tolist() for k,v in poses.items()}
        dump(output / 'drive_trace.json', drive_trace)
        dump(output / 'arm_feedback.json', list(arm_feedback))
        dump(output / 'arm_controller_status.json', arm_status)
        for robot, data in latest.items():
            for key, label in (('costmap', 'costmap'), ('global_costmap', 'global-costmap')):
                if key not in data:
                    continue
                costmap = data[key]
                metadata = costmap.metadata
                pos = metadata.origin.position
                dump(output / f'{robot}-{label}.json', dict(
                    frame=costmap.header.frame_id, resolution=metadata.resolution, x=pos.x, y=pos.y,
                    width=metadata.size_x, height=metadata.size_y, costs=list(costmap.data)))
            if 'path' in data:
                dump(output / f'{robot}-path.json', [[p.pose.position.x, p.pose.position.y]
                     for p in data['path'].poses])
        report['k0_recorded'] = observations.stat().st_size if observations.exists() else 0
        if observations.exists():
            actual = [json.loads(line) for line in observations.read_text(encoding='utf-8').splitlines()]
            journals = [file for file in d1_dir.glob('robot_*') if file.suffix in ('.sqlite', '.sqlite3')]
            expected = d1_expectations(journals)
            report['k0_nav2'] = compare(actual, expected) if expected else {'verdict': 'INCONCLUSIVE'}
    expected = d1_expectations([p for p in d1_dir.iterdir() if p.suffix in ('.sqlite', '.sqlite3')])
    for trial in trials:
        (manipulator, carrier), box = trial['robots'], trial['object_id']
        final = trial['object_final_world']
        moved = float(np.linalg.norm(np.array(final) - trial['object_initial_world']))
        trial['object_moved_m'] = moved
        state = trial['last_task']
        dest = state['spec']['destination_location_id']
        bounds = json.loads(placement.read_text())['locations'][dest]['bounds_xyz']
        if (moved < .50 or state['object_location_id'] != dest
                or not all(lo <= v <= hi for v, (lo, hi) in zip(final, bounds, strict=True))
                or any(step['status'] != 'SUCCEEDED' for step in state['steps'].values())):
            raise RuntimeError(f'Physical delivery not confirmed for {box}')
        with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
            dispatches = db.execute(
                "SELECT robot_id, goal_uuid FROM dispatches WHERE task_id=? "
                "AND operation!='NAVIGATE_TO' AND status='SUCCEEDED' ORDER BY rowid", (trial['task_id'],))
            for robot, uuid in dispatches:
                expected.append(dict(kind='a3', robot=robot, goal_uuid=UUID(uuid).hex, status=4))
        for child in trial['c4_execution_ids']:
            attempt = next(row for row in actual if row['kind'] == 'c4_attempt' and row['execution_id'] == child)
            expected.append({key: attempt[key] for key in ('kind', 'robot', 'goal_uuid', 'execution_id')})
            expected.append(dict(kind='c4', robot=manipulator, goal_uuid=attempt['goal_uuid'], status=4))
        expected.extend([dict(kind='attach_transition', robot=manipulator, object_id=box, attached=value)
                         for value in (True, False, True, False)])
        expected.append(dict(kind='cargo_load', robot=carrier, object_id=box, state=LoadState.STOWED,
                             valid=True, contact=True, in_zone=True))
        expected.append(dict(kind='cargo_load', robot=carrier, object_id=box, state=LoadState.EMPTY, valid=True))
    dump(output / 'k0-expected.json', expected)
    report['k0_full'] = compare(actual, expected)
    if report['k0_full']['verdict'] != 'MATCH':
        raise RuntimeError('Physical movement or independent observation assertion did not pass')
    report['passed'] = True


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--pairs', type=int, choices=(1, 2), default=1)
    parser.add_argument('--distance', type=float, default=TRANSPORT_SHIFT)
    parser.add_argument('--warehouse', action='store_true',
                        help='Drive between the registered warehouse stations and plan the arm after docking')
    parser.add_argument('--intake', action='store_true',
                        help='Warehouse mode where the tasks come from the Gazebo receipt instead of a fixture')
    parser.add_argument('--return-trip', action='store_true', help='Bring every box back after its delivery')
    parser.add_argument('--agent-order', nargs=2, type=Path, metavar=('MODEL', 'RUNTIME'),
                        help='Let the real E1 with this local model order two boxes (signed session, needs --intake)')
    options = parser.parse_args()
    if options.agent_order and not options.intake:
        parser.error('The agent orders tasks from the receipt queue and needs --intake')
    if options.return_trip and not options.intake:
        parser.error('The return trip is registered with D2 and needs --intake')
    options.warehouse |= options.intake
    if not .65 <= options.distance <= .95:
        parser.error('Distance must be between 0.65 and 0.95 m for this fixture')
    folder = options.output
    folder.mkdir(parents=True)
    result = {'passed': False}
    try:
        with ExitStack() as scope:
            run(folder, result, scope, options.pairs, options.distance, options.warehouse,
                options.intake, options.return_trip, options.agent_order)
    except BaseException as error:
        result['error'] = str(error)
        raise
    finally:
        dump(folder / 'result.json', result)
