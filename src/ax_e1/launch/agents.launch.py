"""Start E1 and E2 against D4's authenticated operational topics."""

import json
from pathlib import Path
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_ROLES = {
    'robot_1': 'MANIPULATOR', 'robot_2': 'TRANSPORTER',
    'robot_3': 'MANIPULATOR', 'robot_4': 'TRANSPORTER',
}
IDENTIFIER = re.compile(r'[a-z][a-z0-9_]{0,63}')
ROLE_NAMES = {'MANIPULATOR', 'TRANSPORTER'}
CREDENTIAL_FILES = ('cert.pem', 'key.pem', 'permissions.p7s', 'governance.p7s')


def _launch(context):
    args = {key: LaunchConfiguration(key).perform(context) for key in (
        'team_id', 'robot_roles_json', 'd4_source_id', 'keystore', 'enclave_namespace',
        'use_sim_time', 'model_id', 'inference_argv_json', 'predicates_json', 'inference_timeout_s',
        'route_regions_file', 'route_policy_file', 'registered_transfer_steps_json',
    )}
    roles = json.loads(args['robot_roles_json'])
    if (not isinstance(roles, dict) or not roles
            or any(robot == 'central' or IDENTIFIER.fullmatch(robot) is None or role not in ROLE_NAMES
                   for robot, role in roles.items())):
        raise ValueError('robot_roles_json must map robot IDs to MANIPULATOR or TRANSPORTER')
    if any(IDENTIFIER.fullmatch(args[key]) is None for key in ('team_id', 'd4_source_id')):
        raise ValueError('The registered team ID and D4 source ID are required')

    namespace = args['enclave_namespace']
    if not namespace.startswith('/') or any(IDENTIFIER.fullmatch(part) is None
                                             for part in namespace[1:].split('/')):
        raise ValueError('Specify the namespace of the provisioned Agent enclaves')
    keystore = Path(args['keystore']).expanduser().resolve(strict=True)
    enclaves = {name: f'{namespace}/{name}' for name in ('central', *roles)}
    for enclave in enclaves.values():
        directory = keystore / 'enclaves' / enclave.lstrip('/')
        if not all((directory / filename).is_file() for filename in CREDENTIAL_FILES):
            raise ValueError(f'Incomplete operational Agent enclave: {enclave}')

    common = {'team_id': args['team_id'], 'd4_source_id': args['d4_source_id'],
              'topics_profile': 'operational', 'use_sim_time': args['use_sim_time'] == 'true'}

    def agent(name, executable, parameters):
        enclave = enclaves[name]
        return Node(package='ax_e1', executable=executable,
                    name='e1_central_planner' if name == 'central' else f'e2_{name}',
                    output='screen', ros_arguments=['--enclave', enclave],
                    additional_env={
                        'ROS_SECURITY_ENABLE': 'true',
                        'ROS_SECURITY_STRATEGY': 'Enforce',
                        'ROS_SECURITY_KEYSTORE': str(keystore),
                        'ROS_SECURITY_ENCLAVE_OVERRIDE': enclave,
                    },
                    parameters=[{**common, **parameters}])

    central = agent('central', 'central_planner', {
        'model_id': args['model_id'],
        'inference_argv_json': args['inference_argv_json'],
        'predicates_json': args['predicates_json'],
        'inference_timeout_s': float(args['inference_timeout_s']),
        'route_regions_file': args['route_regions_file'],
        'route_policy_file': args['route_policy_file'],
        'registered_transfer_steps_json': args['registered_transfer_steps_json'],
    })
    return [central, *(agent(robot, 'robot_advisory', {'robot_id': robot, 'role': role})
                       for robot, role in roles.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('team_id'),
        DeclareLaunchArgument('d4_source_id'),
        DeclareLaunchArgument('keystore'),
        DeclareLaunchArgument('enclave_namespace'),
        DeclareLaunchArgument('robot_roles_json', default_value=json.dumps(DEFAULT_ROLES)),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('model_id', default_value=''),
        DeclareLaunchArgument('inference_argv_json', default_value='[]'),
        DeclareLaunchArgument('predicates_json', default_value='{}'),
        DeclareLaunchArgument('inference_timeout_s', default_value='1.5'),
        DeclareLaunchArgument('route_regions_file', default_value=''),
        DeclareLaunchArgument('route_policy_file', default_value=''),
        DeclareLaunchArgument('registered_transfer_steps_json', default_value='[]'),
        OpaqueFunction(function=_launch),
    ])
