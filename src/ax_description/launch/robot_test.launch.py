# 공통 시험 월드 진입점: 월드·모델·센서 브리지를 띄운다. 제어기 활성화는 ax_control simulation.launch.py가 맡는다.
"""Shared robot test world; one, two or four role-separated robots.

제어기 설정·활성화는 A2 ax_control이 소유한다. 이 launch는 월드·모델·센서 브리지만 띄우고,
controller_config_dir가 주어지면 그 폴더의 YAML로 gz_ros2_control 플러그인만 모델에 넣는다.
제어기 활성화(spawner)와 공구 노드는 ``ros2 launch ax_control simulation.launch.py``가 실행한다.
"""
import hashlib
import json
from importlib.util import module_from_spec, spec_from_file_location
import math
import os
import shlex
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Explicit test-fixture roles; operational role/capability ownership belongs to D2.
ROBOT_ROLES = {'robot_1': 'MANIPULATOR', 'robot_2': 'TRANSPORTER',
            'robot_3': 'MANIPULATOR', 'robot_4': 'TRANSPORTER'}
# 모델별 A2 제어기 설정 파일 이름(controller_config_dir 안). 공통 파일 다음에 읽힌다.
CONTROLLER_FILES = {'ax.urdf.xacro': 'ax1_controllers.yaml', 'ax_2.urdf.xacro': 'ax2_controllers.yaml'}
COMMON_CONTROLLER_FILE = 'common_controllers.yaml'
ARM_POSITION_JOINTS = {
    'column_yaw_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint', 'gripper_rotation_joint',
}


def arm_spawn_profiles(filename, selected):
    if not filename:
        return {}
    data = json.loads(Path(filename).read_text(encoding='utf-8'))
    expected = {robot for robot in selected if ROBOT_ROLES[robot] == 'MANIPULATOR'}
    if not isinstance(data, dict) or set(data) != expected:
        raise ValueError('Initial arm profiles must match the active manipulators')
    positions = {}
    for robot, profile in data.items():
        names, values = profile['names'], profile['positions']
        if (profile.get('approved') is not True or len(names) != len(ARM_POSITION_JOINTS)
                or set(names) != ARM_POSITION_JOINTS or len(values) != len(names)
                or not all(type(value) in (int, float) and math.isfinite(value) for value in values)):
            raise ValueError(f'Approved initial joint positions are required for {robot}')
        positions[robot] = dict(zip(names, values))
    return positions


def with_initial_arm_positions(robot_description, positions):
    robot = ET.fromstring(robot_description)
    for name, value in positions.items():
        joint = robot.find(f"./joint[@name='{name}']/limit")
        interface = robot.find(f"./ros2_control/joint[@name='{name}']/state_interface[@name='position']")
        if joint is None or interface is None or not float(joint.get('lower')) <= value <= float(joint.get('upper')):
            raise ValueError(f'Initial arm position for {name} exceeds the generated model limits')
        ET.SubElement(interface, 'param', {'name': 'initial_value'}).text = str(value)
    return ET.tostring(robot, encoding='unicode')


def _module_from_launch_share(package_share, name):
    source = spec_from_file_location(name, package_share / 'launch' / f'{name}.py')
    module = module_from_spec(source)
    source.loader.exec_module(module)
    return module


def simulation_sensor_profile(package_share):
    return _module_from_launch_share(package_share, 'simulation_sensor_profile').sensor_profile(package_share)


# Gazebo 센서 토픽을 로봇별 ROS 경로로 연결한다. 외부 제어 명령을 대신 생성하지 않는다.
def bridges(robot_id, manipulator, tool='epick', *, lazy_cameras=False):
    # 로봇 ID별 namespace로 Gazebo 센서를 ROS에 연결해 다른 로봇의 영상과 섞이지 않게 한다.
    sensor_namespace = '/ax/' + robot_id + '/sensors/'
    configuration = []
    # 센서 스트림은 GZ_TO_ROS 방향과 SENSOR_DATA QoS로 등록한다.
    def add_sensor_bridge(suffix, ros_type, gz_type, *, lazy=False):
        configuration.append({'ros_topic_name': sensor_namespace + suffix,
                       'gz_topic_name': sensor_namespace + suffix, 'ros_type_name': ros_type,
                       'gz_type_name': gz_type, 'direction': 'GZ_TO_ROS',
                       'qos_profile': 'SENSOR_DATA', 'lazy': lazy})
    for name in ('front_lidar', 'rear_lidar'):
        add_sensor_bridge(name + '/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan')
    for name in (['front_rgb', 'arm_rgb'] if manipulator else ['front_rgb']):
        add_sensor_bridge(name + '/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image', lazy=lazy_cameras)
        add_sensor_bridge(name + '/camera_info', 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', lazy=lazy_cameras)
    for name in (['front_rgbd', 'arm_rgbd'] if manipulator else ['front_rgbd']):
        for suffix, ros_type, gz_type in [('image', 'Image', 'Image'), ('depth_image', 'Image', 'Image'),
                                ('points', 'PointCloud2', 'PointCloudPacked'),
                                ('camera_info', 'CameraInfo', 'CameraInfo')]:
            add_sensor_bridge(name + '/' + suffix, 'sensor_msgs/msg/' + ros_type, 'gz.msgs.' + gz_type,
                              lazy=lazy_cameras or suffix == 'points')
    add_sensor_bridge('imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU')
    if manipulator and tool in ('epick', 'suction'):
        add_sensor_bridge(('epick_tof' if tool == 'epick' else 'suction_tof') + '/scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan')
    if not manipulator:
        add_sensor_bridge('cargo_contact', 'ros_gz_interfaces/msg/Contacts', 'gz.msgs.Contacts')
    return configuration


# robot_1~robot_4 출발 위치(world x, y, m). yaw는 0(+X)이다.
DEFAULT_SPAWN_POSITIONS = [(0.0, 0.0), (2.5, -1.5), (-3.0, 0.0), (-3.0, -2.5)]
# 선택 가능한 월드와 월드별 출발 위치는 config/worlds.yaml 한 곳에 둔다(도구들도 같은 파일을 읽는다).
WORLD_CATALOG = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config' / 'worlds.yaml').read_text(encoding='utf-8'))
WORLD_CHOICES = list(WORLD_CATALOG['worlds'])
# Per-world spawn overrides keep each robot clear of walls, racks and cargo.
WORLD_SPAWN_POSITIONS = {name: [tuple(xy) for xy in entry['spawn_positions']]
                         for name, entry in WORLD_CATALOG['worlds'].items()}
CHARGING_PADS = (('source', -15.0, -6.5), ('destination', 18.0, -6.5))
# 큰 영상·점군 발행 노드에 줄 Fast DDS 프로필(config/fastdds_large_data.xml 주석 참고).
DDS_PROFILE_ENV = 'FASTRTPS_DEFAULT_PROFILES_FILE'
GZ_SDF_NAMESPACE = 'https://gazebosim.org'


# 큰 메시지 발행 노드의 추가 환경을 만든다. 사용자가 프로필을 이미 지정했거나 파일이 없으면 비워 둔다.
# rmw_fastrtps가 아닌 RMW는 이 변수를 읽지 않으므로 영향이 없다.
def large_data_env(package_share):
    profile = Path(package_share) / 'config' / 'fastdds_large_data.xml'

    if os.environ.get(DDS_PROFILE_ENV) or not profile.is_file():
        return {}

    return {DDS_PROFILE_ENV: str(profile)}


def profiled_controllers(controllers, profile):
    """Apply the controller rates of a simulation profile."""
    if 'controller_rate_hz' in profile:
        controllers['/**/controller_manager']['ros__parameters']['update_rate'] = profile['controller_rate_hz']
    if 'joint_state_rate_hz' in profile:
        controllers['/**/joint_state_broadcaster'] = {
            'ros__parameters': {'update_rate': profile['joint_state_rate_hz']}}
    return controllers


def performance_world(world, runtime_path, *, step_ms=2, profile=None, serial_postupdates=False,
                      stage_sample=None):
    """Write Gazebo overrides to a private copy of the installed world."""
    tree = ET.parse(world)
    if serial_postupdates:
        ET.register_namespace('gz', GZ_SDF_NAMESPACE)
        world_element = tree.find('./world')
        tag = f'{{{GZ_SDF_NAMESPACE}}}policies'
        policies = world_element.find(tag)
        if policies is None:
            policies = ET.SubElement(world_element, tag)
        postupdates = policies.find('parallel_postupdates')
        if postupdates is None:
            postupdates = ET.SubElement(policies, 'parallel_postupdates')
        postupdates.text = 'false'

    physics = tree.find('./world/physics')
    step = tree.find('./world/physics/max_step_size')
    rate = tree.find('./world/physics/real_time_update_rate')
    if step is None or rate is None or step.text != '0.001' or rate.text != '1000':
        raise ValueError('Development physics profiles require a 1 ms, 1000 Hz warehouse world')
    step.text = f'{step_ms / 1000:g}'
    rate.text = f'{1000 / step_ms:g}'
    if profile:
        if 'real_time_factor' in profile:
            physics.find('real_time_factor').text = str(profile['real_time_factor'])
        dart = physics.find('dart')
        if dart is None:
            dart = ET.SubElement(physics, 'dart')
        detector = dart.find('collision_detector')
        if detector is None:
            detector = ET.SubElement(dart, 'collision_detector')
        detector.text = profile['collision_detector']
        solver = dart.find('solver')
        if solver is None:
            solver = ET.SubElement(dart, 'solver')
        solver_type = solver.find('solver_type')
        if solver_type is None:
            solver_type = ET.SubElement(solver, 'solver_type')
        solver_type.text = profile['solver_type']
    if stage_sample is not None:
        stage_sample(tree)
    target = runtime_path / world.name
    tree.write(target, encoding='utf-8', xml_declaration=True)
    return target


def add_battery_pose_publisher(robot_description, topic, rate_hz):
    root = ET.fromstring(robot_description)
    plugin = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin', {
        'filename': 'gz-sim-pose-publisher-system',
        'name': 'gz::sim::systems::PosePublisher',
    })
    ET.SubElement(plugin, 'topic').text = topic
    ET.SubElement(plugin, 'publish_link_pose').text = 'false'
    ET.SubElement(plugin, 'publish_model_pose').text = 'true'
    ET.SubElement(plugin, 'use_pose_vector_msg').text = 'true'
    ET.SubElement(plugin, 'update_frequency').text = str(rate_hz)
    return ET.tostring(root, encoding='unicode')


# 실행 인자를 평가해 월드·모델·센서 브리지를 구성한다. 제어기 spawner는 만들지 않는다(ax_control 담당).
def setup(context):
    package_share = Path(get_package_share_directory('ax_description'))
    robot_count = int(LaunchConfiguration('robots').perform(context))
    if robot_count not in (1, 2, 4):
        raise ValueError('robots must be 1, 2 or 4')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    controller_config_dir = LaunchConfiguration('controller_config_dir').perform(context)
    control = bool(controller_config_dir)
    common_controllers = Path(controller_config_dir) / COMMON_CONTROLLER_FILE
    if control and not common_controllers.is_file():
        raise ValueError('controller_config_dir must contain ' + COMMON_CONTROLLER_FILE)
    tool_attach = LaunchConfiguration('tool_attach').perform(context).lower() == 'true'
    sensors_enabled = LaunchConfiguration('sensors').perform(context).lower() == 'true'
    shared_battery = LaunchConfiguration('shared_sim_battery').perform(context).lower() == 'true'
    separate_cameras = LaunchConfiguration('separate_camera_bridge').perform(context).lower() == 'true'
    profile, lazy_cameras, camera_width, camera_rate, lidar_rate = simulation_sensor_profile(package_share)
    wheel_slip_override = os.environ.get('AX_SIM_WHEEL_SLIP1')
    wheel_slip = float('0.05' if wheel_slip_override is None else wheel_slip_override)
    default_ax1_speed_slip = 'true' if wheel_slip_override is None else 'false'
    ax1_speed_wheel_slip = os.environ.get(
        'AX_SIM_AX1_SPEED_WHEEL_SLIP', default_ax1_speed_slip).lower()
    if ax1_speed_wheel_slip not in ('true', 'false'):
        raise ValueError('AX_SIM_AX1_SPEED_WHEEL_SLIP must be true or false')
    if not math.isfinite(wheel_slip) or wheel_slip < 0:
        raise ValueError('AX_SIM_WHEEL_SLIP1 must be finite and non-negative')
    tool = LaunchConfiguration('tool').perform(context)
    test_payload_mass = LaunchConfiguration('payload_mass').perform(context)
    if not 0 <= float(test_payload_mass) <= 2.0:
        raise ValueError('Test payload mass must be between 0 and 2 kg')
    # Fresh per-run files prevent concurrent launch instances overwriting configurations.
    runtime = tempfile.TemporaryDirectory(prefix='ax-w1-')
    runtime_path = Path(runtime.name)
    if control and ('controller_rate_hz' in profile or 'joint_state_rate_hz' in profile):
        controllers = profiled_controllers(yaml.safe_load(common_controllers.read_text(encoding='utf-8')), profile)
        common_controllers = runtime_path / COMMON_CONTROLLER_FILE
        common_controllers.write_text(yaml.safe_dump(controllers, sort_keys=False), encoding='utf-8')
    selected_world = LaunchConfiguration('world').perform(context)
    resources = os.pathsep.join([str(package_share.parent), str(Path(get_package_share_directory('robotiq_description')).parent),
                                 str(Path(get_package_share_directory('epick_description')).parent),
                                 os.environ.get('GZ_SIM_RESOURCE_PATH', '')])
    actions = [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources),
               RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: runtime.cleanup()))]
    # 빈 바닥 등은 테스트 도구가 임시 생성한다. 사용자 선택 맵에는 포함하지 않는다.
    test_fixture_world = LaunchConfiguration('test_fixture_world').perform(context)
    world = Path(test_fixture_world) if test_fixture_world else package_share / 'worlds' / selected_world
    if not world.is_file():
        raise ValueError('Selected world is not installed; rebuild ax_description: ' + str(world))
    source_world = world
    spawn_positions = (DEFAULT_SPAWN_POSITIONS if test_fixture_world else
                       WORLD_SPAWN_POSITIONS.get(selected_world, DEFAULT_SPAWN_POSITIONS))
    robot_id_selection = LaunchConfiguration('robot_ids').perform(context)
    selected_indices = ([int(value.removeprefix('robot_')) - 1 for value in robot_id_selection.split(',')]
                        if robot_id_selection else list(range(robot_count)))
    if len(selected_indices) != len(set(selected_indices)) or any(index not in range(4) for index in selected_indices):
        raise ValueError('robot_ids must be unique robot_1 through robot_4')
    robot_ids = [f'robot_{index + 1}' for index in selected_indices]
    spawn_poses = dict(zip(robot_ids, [(*spawn_positions[index], 0.) for index in selected_indices]))
    overrides = json.loads(LaunchConfiguration('robot_spawn_poses').perform(context))
    if not isinstance(overrides, dict) or any(
            robot not in spawn_poses or not isinstance(pose, list) or len(pose) != 3
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in pose)
            for robot, pose in overrides.items()):
        raise ValueError('robot_spawn_poses requires active robot IDs with finite world [x, y, yaw] coordinates')
    spawn_poses.update(overrides)
    stage_sample = None
    fixture = {}
    if LaunchConfiguration('stage_receipt_sample').perform(context) == 'true':
        if test_fixture_world or selected_world != 'planned/ax_warehouse.world':
            raise ValueError('Receipt staging requires the stock textured warehouse')
        receipt = _module_from_launch_share(package_share, 'warehouse_receipt_fixture')
        robot_points = [pose[:2] for pose in spawn_poses.values()] if overrides else spawn_positions
        protected = [*robot_points, *((x, y) for _, x, y in CHARGING_PADS)]
        fixture['source_world_sha256'] = hashlib.sha256(world.read_bytes()).hexdigest()
        targets = json.loads(LaunchConfiguration('receipt_sample_layout').perform(context)) or None

        def stage_sample(tree):
            staged = receipt.stage_stock_samples(tree, protected, targets)
            fixture.update(model=receipt.SAMPLE_NAME, pose_xyz_yaw=staged[receipt.SAMPLE_NAME],
                           objects=staged)
    physics_step_ms = os.environ.get('AX_SIM_PHYSICS_STEP_MS', '1')
    if not profile and physics_step_ms not in ('1', '2'):
        raise ValueError('AX_SIM_PHYSICS_STEP_MS must be 1 or 2')
    serial_postupdates = os.environ.get('AX_SIM_SERIAL_POSTUPDATES', 'false').lower()
    if serial_postupdates not in ('true', 'false'):
        raise ValueError('AX_SIM_SERIAL_POSTUPDATES must be true or false')
    serial_postupdates = serial_postupdates == 'true'
    step_ms = profile['physics_step_ms'] if profile else int(physics_step_ms)
    if profile or physics_step_ms == '2' or serial_postupdates or stage_sample is not None:
        if test_fixture_world:
            raise ValueError('Gazebo performance overrides apply only to catalog warehouse worlds')
        world = performance_world(world, runtime_path, step_ms=step_ms, profile=profile,
                                  serial_postupdates=serial_postupdates, stage_sample=stage_sample)
    if fixture:
        fixture['staged_world_sha256'] = hashlib.sha256(world.read_bytes()).hexdigest()
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ('-r ' if gui else '-r -s --headless-rendering ') + shlex.quote(str(world)),
                          'on_exit_shutdown': 'true'}.items()))
    station_xy = []
    if not test_fixture_world:
        world_name = WORLD_CATALOG['worlds'][selected_world]['gz_world']
        pad = package_share / 'worlds' / 'planned' / 'charging_pad.sdf'
        for name, x, y in CHARGING_PADS:
            station_xy.extend((x, y))
            actions.append(Node(package='ros_gz_sim', executable='create',
                arguments=['-world', world_name, '-file', str(pad),
                           '-name', 'charging_station_' + name,
                           '-x', str(x), '-y', str(y), '-z', '0.005'],
                output='screen'))
    all_bridges = [{'ros_topic_name': '/clock', 'gz_topic_name': '/clock',
                    'ros_type_name': 'rosgraph_msgs/msg/Clock', 'gz_type_name': 'gz.msgs.Clock',
                    'direction': 'GZ_TO_ROS'}]
    camera_bridges = []
    clock_max_hz = os.environ.get('AX_SIM_CLOCK_MAX_HZ', '')
    if clock_max_hz:
        rate = float(clock_max_hz)
        if not math.isfinite(rate) or not 25 <= rate <= 250:
            raise ValueError('AX_SIM_CLOCK_MAX_HZ must be in [25, 250]')
        all_bridges.clear()
        actions.append(Node(package='ax_description', executable='sim_clock_bridge',
                            parameters=[{'max_publish_hz': rate}], output='screen'))
    initial_arm_file = LaunchConfiguration('arm_spawn_profiles_file').perform(context)
    if initial_arm_file and not control:
        raise ValueError('Initial arm profiles require Gazebo ros2_control')
    initial_arms = arm_spawn_profiles(initial_arm_file, robot_ids)
    for robot_index in selected_indices:
        robot_id = 'robot_' + str(robot_index + 1)
        manipulator = ROBOT_ROLES[robot_id] == 'MANIPULATOR'
        robot_namespace = '/ax/' + robot_id
        model_filename = 'ax.urdf.xacro' if manipulator else 'ax_2.urdf.xacro'
        model_mappings = {
            'robot_name': robot_id, 'sensor_robot_id': robot_id,
            'frame_prefix': robot_id + '/',
            'sensors_enabled': 'true' if sensors_enabled else 'false',
            'camera_update_rate_hz': format(camera_rate, 'g'),
            'lidar_update_rate_hz': format(lidar_rate, 'g'),
            'camera_width': camera_width,
            'wheel_slip1': format(wheel_slip, 'g'),
            'ros_namespace': robot_namespace,
            'ros2_control_params': str(Path(controller_config_dir, CONTROLLER_FILES[model_filename])) if control else '',
            'ros2_control_common_params': str(common_controllers) if control else ''}
        if manipulator:
            model_mappings.update({'tof_update_rate_hz': format(float(profile.get('tof_rate_hz', 30.0)), 'g'),
                                   'gripper_model': tool, 'test_payload_mass': test_payload_mass,
                                   'speed_wheel_slip': ax1_speed_wheel_slip,
                                   'tool_attach': 'true' if tool_attach else 'false'})
        robot_description = xacro.process_file(str(package_share / 'urdf' / model_filename),
                                               mappings=model_mappings).toxml()
        if robot_id in initial_arms:
            robot_description = with_initial_arm_positions(robot_description, initial_arms[robot_id])
        pose_topic = ''
        if profile and station_xy and not shared_battery:
            pose_topic = f'{robot_namespace}/sim/battery_pose'
            robot_description = add_battery_pose_publisher(
                robot_description, pose_topic, profile['battery_pose_hz'])
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
            namespace=robot_namespace, parameters=[{'robot_description': robot_description, 'use_sim_time': True,
                                      'frame_prefix': robot_id + '/'}],
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')], output='screen'))
        spawn_x, spawn_y, spawn_yaw = spawn_poses[robot_id]
        spawn_robot = Node(package='ros_gz_sim', executable='create',
            arguments=['-name', robot_id, '-topic', robot_namespace + '/robot_description',
                       '-x', str(spawn_x), '-y', str(spawn_y), '-z', '.42' if manipulator else '.30',
                       '-Y', str(spawn_yaw)],
            output='screen')
        actions.append(spawn_robot)
        if station_xy and not shared_battery:
            actions.append(Node(package='ax_description', executable='sim_battery.py',
                namespace=robot_namespace, parameters=[{'use_sim_time': True,
                    'robot_id': robot_id, 'world_name': world_name,
                    'station_xy': station_xy, 'pose_topic': pose_topic}], output='screen'))
        if sensors_enabled:
            for bridge in bridges(robot_id, manipulator, tool, lazy_cameras=lazy_cameras == 'true'):
                sensor = bridge['ros_topic_name'].split('/')[4]
                if separate_cameras and sensor in ('front_rgb', 'arm_rgb', 'front_rgbd', 'arm_rgbd'):
                    camera_bridges.append(bridge)
                else:
                    all_bridges.append(bridge)
        if manipulator and sensors_enabled and tool in ('epick', 'suction'):
            actions.append(Node(package='ax_description', executable='tof_range.py', namespace=robot_namespace,
                parameters=[{'use_sim_time': True, 'frame_id': robot_id + '/tool_tof_link',
                             'input_topic': 'sensors/' + ('epick_tof' if tool == 'epick' else 'suction_tof') + '/scan'}], output='screen'))
    if station_xy and shared_battery:
        actions.append(Node(package='ax_description', executable='sim_battery.py', namespace='/ax',
                            parameters=[{'use_sim_time': True, 'robot_ids_csv': ','.join(robot_ids),
                                         'world_name': world_name, 'station_xy': station_xy}], output='screen'))
    bridge_file = runtime_path / 'bridge.yaml'
    bridge_file.write_text(yaml.safe_dump(all_bridges))
    # 영상·깊이·점군을 ROS로 내는 발행자이므로 큰 메시지 DDS 프로필을 이 노드에만 준다.
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': str(bridge_file), 'use_sim_time': True}], output='screen',
        additional_env={} if camera_bridges else large_data_env(package_share)))
    if camera_bridges:
        camera_bridge_file = runtime_path / 'camera_bridge.yaml'
        camera_bridge_file.write_text(yaml.safe_dump(camera_bridges), encoding='utf-8')
        actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
                            parameters=[{'config_file': str(camera_bridge_file), 'use_sim_time': True}],
                            output='screen', additional_env=large_data_env(package_share)))
    manifest = {'robots': len(selected_indices), 'robot_ids': robot_ids,
                'control': control, 'world': str(world), 'source_world': str(source_world),
                'world_sha256': hashlib.sha256(world.read_bytes()).hexdigest(),
                'bridge_count': len(all_bridges) + len(camera_bridges),
                'separate_camera_bridge_count': len(camera_bridges), 'receipt_fixture': fixture,
                'initial_arm_positions': initial_arms, 'robot_spawn_poses': spawn_poses,
                'shared_sim_battery': bool(station_xy and shared_battery),
                'sensors': {'enabled': sensors_enabled, 'camera_width': int(camera_width),
                            'camera_rate_hz': camera_rate, 'lidar_rate_hz': lidar_rate,
                            'lazy_cameras': lazy_cameras == 'true'},
                'physics': {**profile, 'step_ms': step_ms, 'serial_postupdates': serial_postupdates}}
    serialized = json.dumps(manifest, indent=2) + '\n'
    (runtime_path / 'manifest.json').write_text(serialized, encoding='utf-8')
    manifest_file = LaunchConfiguration('simulation_manifest_file').perform(context)
    if manifest_file:
        with Path(manifest_file).open('x', encoding='utf-8') as stream:
            stream.write(serialized)
    return actions


# launch 인자와 실행 구성을 반환한다. 이 함수 호출만으로 즉시 로봇을 움직이지는 않는다.
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=WORLD_CATALOG['default'],
                              choices=WORLD_CHOICES),
        DeclareLaunchArgument('test_fixture_world', default_value='',
                              description='Test-only generated SDF fixture; not a selectable map'),
        DeclareLaunchArgument('stage_receipt_sample', default_value='false', choices=['true', 'false'],
                              description='Start the stock brown box in the Gazebo intake zone'),
        DeclareLaunchArgument('receipt_sample_layout', default_value='{}',
                              description='Stock receipt sample IDs and world x, y, yaw'),
        DeclareLaunchArgument('arm_spawn_profiles_file', default_value='',
                              description='Approved joint positions for Gazebo startup'),
        DeclareLaunchArgument('robot_spawn_poses', default_value='{}',
                              description='Optional active robot IDs mapped to Gazebo world [x, y, yaw]'),
        DeclareLaunchArgument('simulation_manifest_file', default_value='',
                              description='Optional new file for the effective simulation settings'),
        DeclareLaunchArgument('robots', default_value='2', choices=['1', '2', '4']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('controller_config_dir', default_value='',
                              description='A2 ax_control config folder; empty spawns models without ros2_control'),
        DeclareLaunchArgument('tool_attach', default_value='false', choices=['true', 'false'],
                              description='Add the A2 suction attach plugin (epick/suction only)'),
        DeclareLaunchArgument('sensors', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('shared_sim_battery', default_value='false', choices=['true', 'false'],
                              description='Subscribe to world poses once for all simulated batteries'),
        DeclareLaunchArgument('separate_camera_bridge', default_value='false', choices=['true', 'false'],
                              description='Keep camera conversion in a separate Gazebo bridge process'),
        DeclareLaunchArgument('tool', default_value='epick', choices=['epick', 'suction', 'primitive', 'robotiq', 'parallel_wide']),
        DeclareLaunchArgument('payload_mass', default_value='0.0', description='Fixed test mass at TCP, not suction success'),
        DeclareLaunchArgument('robot_ids', default_value='', description='Optional comma-separated robot IDs'),
        OpaqueFunction(function=setup)])
