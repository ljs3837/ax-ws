"""Start the team Gazebo launch with isolated ROS and Gazebo discovery."""

import argparse
from contextlib import closing, contextmanager, ExitStack
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import socket
import sqlite3
import subprocess
from tempfile import gettempdir, mkdtemp
import time
from uuid import uuid4

REPOSITORY = Path(__file__).resolve().parents[1]
WORKFLOWS = ('intake-preview', 'intake-prepare', 'intake-overhead', 'intake-qualify', 'intake-transport')
TEAM_DOMAINS = range(141, 232)


def _qualification_arguments(directory, options):
    bundle = directory / 'qualification.json'
    manifest = json.loads(bundle.read_text(encoding='utf-8'))
    assignment = manifest['assignment']
    values = {name: row['path'] for name, row in manifest['inputs'].items()}
    pair = [assignment[key] for key in ('manipulator_robot_id', 'transporter_robot_id')]
    robot_ids = options.get('robot_ids', ','.join(pair))
    if not set(pair) <= set(robot_ids.split(',')):
        raise ValueError('The qualification launch must include both assigned robots')
    values.update(enable_sim_drive='true', enable_sim_arm='true', execute_post_contact='true',
                  stage_receipt_sample='true', receipt_observation_source='off',
                  only_intake_tasks='false', auto_gazebo_profiles='false', c1_weights='off',
                  qualification_file=str(bundle),
                  robot_ids=robot_ids)
    for field in ('arm_retraction_profiles_file', 'sim_placement_file', 'safety_robot_params_files'):
        if not options.get(field):
            raise ValueError(f'Qualification requires launch input {field}')
    if (directory / 'd2.sqlite').exists():
        raise ValueError('Qualification needs a new state directory for each run')
    if any(key in options and options[key] != value for key, value in values.items()):
        raise ValueError('Qualification uses the task and inputs in qualification.json')
    if not 0 < float(options.get('k0_seconds', '900')) < float('inf'):
        raise ValueError('Qualification requires independent K0 recording')
    return {'k0_seconds': '900', **options, **values}


class QualificationProgress:
    def __init__(self, directory, seconds):
        from ax_fleet_manager import group_model as gm

        self.task_id = json.loads((directory / 'qualification.json').read_text(encoding='utf-8'))['task_id']
        self.database = directory / 'd2.sqlite'
        self.finished = {gm.TASK_COMPLETED: 'COMPLETED', gm.TASK_CANCELED: 'CANCELED', gm.TASK_FAILED: 'FAILED'}
        self.deadline = time.monotonic() + 120. + float(seconds)

    def outcome(self):
        if self.database.is_file():
            try:
                with closing(sqlite3.connect(self.database.as_uri() + '?mode=ro', uri=True, timeout=.05)) as connection:
                    item = connection.execute('SELECT state_json FROM tasks WHERE task_id=?', (self.task_id,)).fetchone()
            except sqlite3.OperationalError:
                item = None
            if item:
                phase = self.finished.get(json.loads(item[0])['task_state'])
                if phase:
                    return phase
        return 'TIMEOUT' if time.monotonic() >= self.deadline else ''


def workflow_arguments(workflow, directory, options):
    if workflow is None:
        return options
    if workflow == 'intake-qualify':
        return _qualification_arguments(directory, options)
    transport = workflow == 'intake-transport'
    required = {'enable_sim_drive': str(transport).lower(), 'enable_sim_arm': str(transport).lower(),
                'retain_intake_for_transport': str(workflow in ('intake-prepare', 'intake-overhead')).lower(),
                'only_intake_tasks': 'true'}
    defaults = {'stage_receipt_sample': 'true'}
    if workflow == 'intake-overhead':
        # Fixed rev3 observation fixture only. The arm does not execute a trajectory.
        required.update(
            robot_ids='robot_1', c1_robot_id='robot_1', c1_imgsz='576',
            initial_poses='robot_1=-2.700000,-2.294509,0.68308600',
            preview_arm_pose_file=str(REPOSITORY / 'tools/fixtures/rev3_overhead_arm.json'),
            gazebo_start_at_initial_poses='true', gazebo_ax1_camera_base_height_m='0.38908',
            receipt_observation_source='gazebo_surface', agent_mode='off',
            stage_receipt_sample='true', receipt_sample_count='1', map_revision='3')
    if transport:
        from install_verified_gazebo_intake import bundle_paths, initialize_bundle

        if 'c1_robot_id' not in options and 'c1_robot_ids' not in options:
            robots = options.get('robot_ids', 'robot_1,robot_2,robot_3,robot_4').split(',')
            defaults['c1_robot_ids'] = ','.join(robot for robot in robots if robot in ('robot_1', 'robot_3'))
        defaults['execute_post_contact'] = 'true'
        supporting = ['arm_retraction_profiles_file', 'sim_placement_file', 'safety_robot_params_files']
        if options.get('gazebo_receipt_profile') or options.get('stage_receipt_sample') == 'false':
            supporting.append('sim_cargo_geometry_file')
        missing = [key for key in supporting if not options.get(key)]
        if missing:
            raise ValueError('Transport requires launch inputs: ' + ', '.join(missing))
        required.update({name: str(path) for name, path in bundle_paths(directory / 'intake_bundle').items()},
                        require_intake_surface='true')
    conflicting = [key for key, value in required.items() if key in options and options[key] != value]
    if conflicting:
        raise ValueError(f'{workflow} controls these launch arguments: ' + ', '.join(conflicting))
    if transport:
        initialize_bundle(directory / 'intake_bundle')
    return {**defaults, **options, **required}


def _domain_is_in_use(domain):
    value = f'ROS_DOMAIN_ID={domain}'.encode()
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal() or int(process.name) == os.getpid():
            continue
        try:
            if value in (process / 'environ').read_bytes().split(b'\0'):
                return True
        except OSError:
            continue
    return False


@contextmanager
def choose_domain(probe, domain_id=None):
    directory = Path(gettempdir()) / 'ax_team_domains'
    directory.mkdir(exist_ok=True)
    if domain_id is not None and domain_id not in TEAM_DOMAINS:
        raise ValueError('A team Gazebo domain must be in 141–231')
    domains = list(TEAM_DOMAINS) if domain_id is None else [domain_id]
    pivot = os.getpid() % len(domains)
    rejected = []
    for domain in domains[pivot:] + domains[:pivot]:
        with (directory / f'{domain}.lock').open('ab') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            if _domain_is_in_use(domain):
                continue
            reason = probe(domain)
            if reason:
                rejected.append(f'{domain}: {reason}')
                if len(rejected) == 8:
                    break
                continue
            yield domain
            return
    details = '\n' + '\n'.join(rejected) if rejected else ''
    raise RuntimeError('No isolated team ROS domain is available' + details)


def discovery_probe_result(stdout, pid):
    own_node = f'/_ros2cli_{pid}'
    for line in stdout.splitlines():
        line = re.sub(r'\x1b\[[0-9;]*m', '', line).strip()
        if not line or line == own_node:
            continue
        if line.startswith('/'):
            return 'existing ROS nodes were discovered'
        if 'RTPS_TRANSPORT_SHM' not in line or 'open_and_lock_file failed' not in line:
            return line
    return ''


def finish(process):
    for sig, seconds in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=seconds)
        except subprocess.TimeoutExpired:
            continue
        break


def run(directory, launch_arguments, workflow=None, domain_id=None, middleware='rmw_fastrtps_cpp'):
    from gazebo_session_environment import FAST, configure_transport

    if any(':=' not in arg or not arg.split(':=', 1)[0] for arg in launch_arguments):
        raise ValueError('Launch arguments must use name:=value')
    overrides = dict(arg.split(':=', 1) for arg in launch_arguments)
    if len(overrides) != len(launch_arguments):
        raise ValueError('Each launch argument may occur once')
    if 'state_dir' in overrides:
        raise ValueError('Use --state-dir on the session wrapper to retain logs and ledgers together')
    directory.mkdir(parents=True, exist_ok=True)
    logs = directory / 'sessions'
    logs.mkdir(exist_ok=True)
    session_dir = Path(mkdtemp(prefix='gazebo-', dir=logs))
    env = dict(os.environ)
    for name in ('ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY', 'ROS_STATIC_PEERS',
                 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY',
                 'ROS_SECURITY_ENCLAVE_OVERRIDE'):
        env.pop(name, None)
    with ExitStack() as scope:
        state_lock = scope.enter_context((directory / '.gazebo-team.lock').open('ab'))
        try:
            fcntl.flock(state_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'The team ledgers are active in another session: {directory}') from exc
        overrides = workflow_arguments(workflow, directory, overrides)
        # The installed DDS profile already restricts discovery to loopback.
        # LOCALHOST would add RMW's default shared-memory transport on top of it.
        configure_transport(env, middleware)
        env.update(GZ_PARTITION=f'ax_team_{uuid4().hex}', ROS_HOME=str(session_dir / 'ros'))

        def probe_domain(domain):
            with subprocess.Popen(['ros2', 'node', 'list', '--no-daemon', '--all', '--spin-time', '2'],
                                  cwd=REPOSITORY, env={**env, 'ROS_DOMAIN_ID': str(domain)},
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as process:
                try:
                    stdout, stderr = process.communicate(timeout=15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.communicate()
                    return 'ROS discovery probe timed out'
                if process.returncode:
                    return stderr.strip() or f'ROS probe exited with status {process.returncode}'
                return discovery_probe_result(stdout, process.pid)

        domain = scope.enter_context(choose_domain(probe_domain, domain_id))
        env['ROS_DOMAIN_ID'] = str(domain)
        discovery = None
        if middleware == FAST and not overrides.get('agent_keystore'):
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as socket_probe:
                socket_probe.bind(('127.0.0.1', 0))
                port = socket_probe.getsockname()[1]
            server_log = scope.enter_context((session_dir / 'discovery.log').open('w', encoding='utf-8'))
            discovery = subprocess.Popen(['fast-discovery-server', '-i', '0', '-l', '127.0.0.1',
                                          '-p', str(port), '-x', str(REPOSITORY /
                                          'src/ax_description/config/fastdds_discovery_server.xml')],
                                         env=env, stdout=server_log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
            scope.callback(finish, discovery)
            time.sleep(.3)
            if discovery.poll() is not None:
                raise RuntimeError(f'Local DDS discovery server failed; see {server_log.name}')
            env['ROS_DISCOVERY_SERVER'] = f'127.0.0.1:{port}'
        cmd = ['ros2', 'launch', str(REPOSITORY / 'tools/team_simulation.launch.py'),
               f'state_dir:={directory}']
        if 'auto_gazebo_profiles' not in overrides:
            weights = overrides.get('c1_weights', 'auto')
            if weights == 'auto':
                weights = REPOSITORY / 'vision_models/box_w4_textured/weights/last.pt'
            default_profiles = str(bool(weights and weights != 'off' and Path(weights).is_file())).lower()
            cmd.append(f'auto_gazebo_profiles:={default_profiles}')
        cmd.extend(f'{key}:={value}' for key, value in overrides.items())
        manifest = {'domain': domain, 'gazebo_partition': env['GZ_PARTITION'], 'middleware': middleware,
                    'discovery': env.get('ROS_DISCOVERY_SERVER'), 'command': cmd, 'workflow': workflow}
        (session_dir / 'session.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2),
                                                 encoding='utf-8')
        print(f'Gazebo session {domain} | {session_dir}', flush=True)
        qualification = (QualificationProgress(directory, overrides['k0_seconds'])
                         if workflow == 'intake-qualify' else None)
        process = subprocess.Popen(cmd, cwd=REPOSITORY, env=env, start_new_session=True)
        scope.callback(finish, process)
        try:
            while True:
                try:
                    exit_code = process.wait(timeout=1.)
                    if qualification is None:
                        return exit_code
                    outcome = qualification.outcome() or 'LAUNCH_EXITED'
                except subprocess.TimeoutExpired:
                    if discovery is not None and discovery.poll() is not None:
                        raise RuntimeError(f'Local DDS discovery server stopped; see {server_log.name}')
                    outcome = qualification.outcome() if qualification is not None else ''
                    if not outcome:
                        continue
                (session_dir / 'qualification-result.json').write_text(
                    json.dumps({'task_id': qualification.task_id, 'outcome': outcome}, indent=2) + '\n',
                    encoding='utf-8')
                print(f'Gazebo qualification task {outcome} | {qualification.task_id}', flush=True)
                return 0 if outcome == 'COMPLETED' else 1
        except KeyboardInterrupt:
            return 130


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state-dir', type=Path, help='Directory for the ledgers and launch records')
    parser.add_argument('--workflow', choices=WORKFLOWS)
    parser.add_argument('--middleware', choices=('rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp'),
                        default='rmw_fastrtps_cpp')
    parser.add_argument('--domain-id', type=int, help='Use an isolated domain matching a signed SROS2 keystore')
    parser.add_argument('args', nargs='*', help='Arguments passed to the ROS launch')
    args = parser.parse_args()
    if args.workflow in ('intake-prepare', 'intake-overhead', 'intake-qualify', 'intake-transport') and args.state_dir is None:
        parser.error('This intake workflow requires an explicit --state-dir')
    directory = args.state_dir.expanduser().resolve() if args.state_dir else Path(mkdtemp(prefix='ax-team-'))
    return run(directory, args.args, workflow=args.workflow, domain_id=args.domain_id, middleware=args.middleware)


if __name__ == '__main__':
    raise SystemExit(main())
