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
from check_tool_attach import BOX_BELOW_TCP_M, BOX_SIZE_M, spawn_box
from check_k0_observations import compare, d1_expectations


STATE = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WORLD_MAP_X = -T_WORLD_MAP[0]
ROBOTS = ('robot_1', 'robot_2')
TASK_TOPIC = '/ax/dev/team_transport/transport_tasks'
CARGO = 'team_transport_box'
TRANSPORT_SHIFT = .90
INITIAL = {'robot_1': (-20.1, -3.25, .39), 'robot_2': (-20.1, -2.08, .27)}
PAIRS = (ROBOTS, ('robot_3', 'robot_4'))
BOXES = (CARGO, CARGO + '_b')
EXTRA_INITIAL = {'robot_3': (-15.8, -3.25, .39), 'robot_4': (-15.8, -2.08, .27)}
TRAVEL = [.526120, .825143, -.101008, -.724135, 0.0]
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


def run(output, report, stack, pair_count=1, distance=TRANSPORT_SHIFT):
    pairs = PAIRS[:pair_count]
    robots = tuple(robot for pair in pairs for robot in pair)
    boxes = BOXES[:pair_count]
    initial_positions = INITIAL if pair_count == 1 else {**INITIAL, **EXTRA_INITIAL}
    report.update(pair_count=pair_count, distance_m=distance)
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
    processes = {}

    def process(label, *command):
        stream = stack.enter_context((output / f'{label}.log').open('w'))
        runner = subprocess.Popen(command, stdout=stream, stderr=stream, start_new_session=True)
        stack.callback(stop_group, runner)
        processes[label] = runner
        return runner

    def launch(label, *args):
        return process(label, 'ros2', 'launch', *args)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as address:
        address.bind(('127.0.0.1', 0))
        port = address.getsockname()[1]
    discovery = process('discovery', 'fast-discovery-server', '-i', '0', '-l', '127.0.0.1', '-p', str(port))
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
        end = time.monotonic() + seconds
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
        command = f'name: "{robot}" position {{x:{x} y:{y} z:{z}}} orientation {{w:1}}'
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
    launch('nav2', 'ax_navigation', 'navigation.launch.py', ids, 'handoff_segment:=true')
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
    batches = []
    for i, (manipulator, carrier) in enumerate(pairs):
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
    for trial, box in zip(trials, boxes):
        trial['object_initial_world'] = poses[box][0].tolist()
    store = output / 'd2.sqlite'
    TaskStore(store).close()
    manipulation_timeout = 95.0
    launch('team', 'ax_task_executor', 'team_handoff.launch.py', ids,
           'robot_models:=' + ','.join(['AX_1', 'AX_2'] * pair_count),
           'retraction_duration_s:=14.0', 'retraction_timeout_s:=25.0',
           f'pick_and_place_timeout_s:={manipulation_timeout}',
           'with_w3:=true', 'with_c4:=true', 'enable_pick_and_place:=true', 'enable_handoff_checks:=true',
           f'regions_file:={regions}', f'grant_policy_file:={policy}',
           f'corridor_database:={output / "d3.sqlite"}', f'fleet_tasks_topic:={TASK_TOPIC}',
           f'c4_verified_trajectories_file:={paths}', f'arm_retraction_profiles_file:={rest}',
           f'sim_cargo_geometry_file:={cargo}', 'sim_complete_cargo_geometry:=true',
           f'assignment_d2_store_path:={store}', 'assignment_fleet_source:=d2_dev_mixed:store')
    peers = [ActionClient(node, ExecuteLocalTask, f'/ax/{r}/executor/execute_local_task') for r in robots]
    peers.extend(ActionClient(node, ManipulateObject, f'/ax/{r}/manipulation/execute') for r, _ in pairs)
    for peer in peers:
        stack.callback(peer.destroy)
    wait('Both A3 action servers and the real C4 action server discovered',
         lambda: all(peer.server_is_ready() for peer in peers), 50)
    observations = output / 'k0.jsonl'
    observer = process('k0', sys.executable, str(ROOT / 'tools/check_k0_observations.py'),
                       'capture', str(observations), '--robots', *robots, '--seconds', '680')
    wait('Independent K0 stream ready', lambda: observations.is_file(), 10)
    d1_dir = output / 'd1'
    launch('d2', 'ax_fleet_manager', 'd2_live_dev.launch.py', ids, f'store_path:={store}',
           f'manipulation_result_timeout_s:={manipulation_timeout + 5.0}',
           f'd1_store_dir:={d1_dir}', f'live_file:={fixture}', f'output_topic:={TASK_TOPIC}',
           f'a3_goal_inputs_file:={goals}', f'corridor_regions_file:={regions}',
           f'corridor_policy_file:={policy}', f'arm_retraction_profiles_file:={rest}',
           f'sim_placement_file:={placement}')

    def d2_admitted():
        with sqlite3.connect(store.as_uri() + '?mode=ro', uri=True) as db:
            exists = all(db.execute('SELECT 1 FROM tasks WHERE task_id = ?', (trial['task_id'],)).fetchone()
                         for trial in trials)
        if not exists and '[ERROR] [d2_dev_live-' in (output / 'd2.log').read_text(encoding='utf-8'):
            raise RuntimeError('D2 failed during startup. See d2.log.')
        return bool(exists)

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
            completed = [observe_one(db, trial, wall) for trial in trials]
            return all(completed)

    def observe_one(db, trial, wall):
        progress = trial['task_progress']
        task_id = trial['task_id']
        row = db.execute('SELECT state_json FROM tasks WHERE task_id=?', (task_id,)).fetchone()
        if not row:
            return False
        state = json.loads(row[0])
        phase = state['task_state']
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
        return phase == gm.TASK_COMPLETED

    try:
        wait('D2 completed one end-to-end Gazebo transport', observe_task, 550)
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
            if 'costmap' in data:
                costmap = data['costmap']
                metadata = costmap.metadata
                pos = metadata.origin.position
                dump(output / f'{robot}-costmap.json', dict(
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
    for trial, (manipulator, carrier), box in zip(trials, pairs, boxes):
        moved = float(np.linalg.norm(poses[box][0] - trial['object_initial_world']))
        trial['object_moved_m'] = moved
        state = trial['last_task']
        dest = state['spec']['destination_location_id']
        bounds = json.loads(placement.read_text())['locations'][dest]['bounds_xyz']
        if (moved < .50 or state['object_location_id'] != dest
                or not all(lo <= v <= hi for v, (lo, hi) in zip(poses[box][0], bounds, strict=True))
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
    options = parser.parse_args()
    if not .65 <= options.distance <= .95:
        parser.error('Distance must be between 0.65 and 0.95 m for this fixture')
    folder = options.output
    folder.mkdir(parents=True)
    result = {'passed': False}
    try:
        with ExitStack() as scope:
            run(folder, result, scope, options.pairs, options.distance)
    except BaseException as error:
        result['error'] = str(error)
        raise
    finally:
        dump(folder / 'result.json', result)
