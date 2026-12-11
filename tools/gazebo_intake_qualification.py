"""Prepare an isolated Gazebo qualification run and attest its observed handoff results."""

import argparse
from contextlib import closing
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sqlite3
from uuid import uuid4

import yaml

from ament_index_python.packages import get_package_share_directory
from ax_fleet_manager import group_model as gm
from ax_fleet_manager.a3_budget import check_handoff_budgets
from ax_fleet_manager.execution_ids import intake_action_executions
from ax_fleet_manager.runtime import pristine_intake, spare_waiting_for_inputs
from ax_fleet_manager.task_store import state_from_dict
from install_verified_gazebo_intake import _observed_successes, _read, publish
from prepare_gazebo_team_profiles import EXAMPLE_OBJECT, SECOND_OBJECT, _boxes


def _sha256(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _write(path, value):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def _load_task(database, task_id):
    uri = database.resolve(strict=True).as_uri() + '?mode=ro'
    with closing(sqlite3.connect(uri, uri=True, timeout=.5)) as connection:
        connection.execute('BEGIN')
        row = connection.execute('SELECT state_json FROM tasks WHERE task_id=?', (task_id,)).fetchone()
        if row is None:
            raise ValueError(f'D2 ledger has no task {task_id}')
        dispatched = connection.execute('SELECT 1 FROM dispatches WHERE task_id=? LIMIT 1', (task_id,)).fetchone()
    return state_from_dict(json.loads(row[0])), dispatched


def _exact_motion(draft, state, assignment):
    spec = state.spec
    if any(assignment[key] != getattr(spec, key)
           for key in ('root_execution_id', 'task_revision', 'map_revision', 'object_id')):
        raise ValueError('Draft does not describe the queued task')
    if spare_waiting_for_inputs(state) and (
            assignment.get('assignment_id') != state.assignment.assignment_id
            or assignment.get('assignment_generation') != state.assignment.assignment_generation
            or (assignment['manipulator_robot_id'], assignment['transporter_robot_id'])
            != state.assignment.robots()):
        raise ValueError('Qualification draft does not match the recorded spare assignment')
    catalog = draft['c4_trajectory_catalog']
    targets = catalog['executions']
    bindings = intake_action_executions(spec.root_execution_id)
    grants = check_handoff_budgets(bindings, {parent: row['budgets']
                                             for parent, row in draft['a3_goal_inputs'].items()})
    if (draft.get('simulation_only') is not True or catalog.get('approved') is not False
            or set(targets) != set(grants) or set(draft['screening']) != set(grants)):
        raise ValueError('Expected one Gazebo draft with four screened C4 executions')
    for child, trajectory in targets.items():
        screening = draft['screening'][child]
        paths = (screening.get('screening'), screening.get('post_contact_screening'))
        if (trajectory['object_id'] != spec.object_id or not trajectory.get('base_anchor')
                or trajectory.get('peer_anchor', {}).get('robot_id') != assignment['transporter_robot_id']
                or not trajectory.get('post_contact')
                or any(not path or any(row.get('allowed') is not True for row in path) for path in paths)):
            raise ValueError(f'Incomplete sampled contact or retreat proof for {child}')
    return catalog, grants


def prepare(source_dir, draft_file, output_dir):
    source_dir, output_dir = source_dir.resolve(strict=True), output_dir.resolve()
    if output_dir == source_dir or source_dir in output_dir.parents:
        raise ValueError('Use a separate state directory for qualification')
    raw, draft = _read(draft_file)
    assignments = draft['assignment_record']
    if len(assignments) != 1:
        raise ValueError('Qualification needs a single task and robot pair')
    task_id, pair = next(iter(assignments.items()))
    state, dispatched = _load_task(source_dir / 'd2.sqlite', task_id)
    spare = not dispatched and spare_waiting_for_inputs(state)
    if not pristine_intake(state, dispatched) and not spare:
        raise ValueError('Qualification source must still be a pristine queued task')
    catalog, _ = _exact_motion(draft, state, pair)
    intake_manifest = _read(source_dir / 'intake-session.json')[1]
    profile = intake_manifest['receipt_profile']
    if not profile or not intake_manifest['layout'] or intake_manifest['stage_sample'] != 'true':
        raise ValueError('Qualification requires the prepared stock receipt layout')
    world = Path(get_package_share_directory('ax_description')) / 'worlds/planned/ax_warehouse.world'
    if profile.get('world_sha256') != _sha256(world):
        raise ValueError('The qualification scene must use the prepared warehouse world')
    cargo = {name: dimensions for name, (dimensions, _) in _boxes(world).items()}
    if SECOND_OBJECT in intake_manifest['layout']:
        cargo[SECOND_OBJECT] = cargo[EXAMPLE_OBJECT]
    qualifier = gm.parse_assignment({
        'assignment_id': 'asg-' + str(uuid4()), 'assignment_generation': 1,
        'manipulator_robot_id': pair['manipulator_robot_id'], 'transporter_robot_id': pair['transporter_robot_id'],
    })
    output_dir.mkdir(parents=True)
    live_file = output_dir / 'qualification-live.json'
    intake_file = output_dir / 'qualification-intake.json'
    profile_file = output_dir / 'qualification-receipt.yaml'
    a3_file = output_dir / 'qualification-a3.json'
    c4_file = output_dir / 'qualification-c4.json'
    cargo_file = output_dir / 'qualification-cargo.json'
    raw_draft = output_dir / 'qualification-draft.json'
    _write(live_file, {'fixture_id': 'gazebo_intake_qualification',
                       'note': 'Isolated Gazebo handoff qualification for the exact prepared task',
                       'catalog': intake_manifest['intake']['catalog'], 'tasks': [asdict(state.spec)],
                       'assignments': {task_id: asdict(qualifier)}})
    _write(intake_file, intake_manifest['intake'])
    with profile_file.open('x', encoding='utf-8') as stream:
        yaml.safe_dump(profile, stream, allow_unicode=True)
    _write(a3_file, draft['a3_goal_inputs'])
    _write(c4_file, {**catalog, 'approved': True, 'scope': 'gazebo_qualification'})
    _write(cargo_file, cargo)
    with raw_draft.open('xb') as stream:
        stream.write(raw)
    files = {'live_file': live_file, 'intake_file': intake_file, 'gazebo_receipt_profile': profile_file,
             'a3_goal_inputs_file': a3_file, 'c4_verified_trajectories_file': c4_file,
             'sim_cargo_geometry_file': cargo_file}
    _write(output_dir / 'qualification.json', {
        'task_id': task_id, 'source_state_dir': str(source_dir), 'assignment': asdict(qualifier),
        'draft_sha256': _sha256(raw_draft),
        'world_sha256': profile['world_sha256'], 'expected_layout': intake_manifest['layout'],
        'inputs': {key: {'path': str(path), 'sha256_at_start': _sha256(path)} for key, path in files.items()},
    })
    return {'state_dir': str(output_dir), 'robots': list(qualifier.robots()),
            'launch_args': [*(f'{key}:={path}' for key, path in files.items()),
                            'enable_sim_drive:=true', 'enable_sim_arm:=true', 'execute_post_contact:=true',
                            'stage_receipt_sample:=true', 'receipt_observation_source:=off']}


def record(output_dir, configuration_file, output):
    output_dir = output_dir.resolve(strict=True)
    _, config = _read(configuration_file)
    _, qualification = _read(output_dir / 'qualification.json')
    if (configuration_file.resolve().parent.parent != output_dir
            or any(config['launch'].get(key) != 'true' for key in
                   ('enable_sim_drive', 'enable_sim_arm', 'execute_post_contact', 'stage_receipt_sample'))
            or config['launch'].get('receipt_observation_source') != 'off'
            or config['inputs'].get('qualification_file') != {
                'path': str(output_dir / 'qualification.json'),
                'sha256_at_start': _sha256(output_dir / 'qualification.json')}
            or 'intake_assignments_file' in config['inputs']
            or any(config['inputs'].get(key) != row or _sha256(Path(row['path'])) != row['sha256_at_start']
                   for key, row in qualification['inputs'].items())):
        raise ValueError('The run manifest does not bind the isolated qualification motion and inputs')
    raw, draft = _read(output_dir / 'qualification-draft.json')
    if hashlib.sha256(raw).hexdigest() != qualification['draft_sha256']:
        raise ValueError('Original qualification draft has changed')
    required = {'arm_retraction_profiles_file', 'sim_placement_file', 'regions_file',
                'grant_policy_file', 'map_yaml', 'map_info', 'map_image'}
    required.update(f'a4_safety/{robot}' for robot in config['launch']['robot_ids'].split(','))
    for label in sorted(required):
        artifact = config['inputs'].get(label)
        if not artifact or artifact.get('sha256_at_start') != _sha256(Path(artifact['path'])):
            raise ValueError(f'Qualification input changed or was not recorded: {label}')
    simulation = _read(Path(config['outputs']['simulation_manifest']))[1]
    scene = simulation['receipt_fixture']
    actual = scene['objects']
    expected = qualification['expected_layout']
    if (scene['source_world_sha256'] != qualification['world_sha256'] or set(actual) != set(expected)
            or any(len(actual[name]) != 4 or not all(math.isclose(have, planned, rel_tol=0., abs_tol=1e-8)
                   for have, planned in zip((actual[name][0], actual[name][1], actual[name][3]), pose))
                   for name, pose in expected.items())):
        raise ValueError('The run used a different warehouse or staged layout')
    arm_profiles = _read(Path(config['inputs']['arm_retraction_profiles_file']['path']))[1]
    initial = {robot: dict(zip(profile['names'], profile['positions'])) for robot, profile in arm_profiles.items()}
    if simulation.get('initial_arm_positions') != initial:
        raise ValueError('The run did not use the recorded initial arm profiles')
    task_id = qualification['task_id']
    state, _ = _load_task(output_dir / 'd2.sqlite', task_id)
    if state.assignment != gm.parse_assignment(qualification['assignment']):
        raise ValueError('The D2 ledger contains a different qualification assignment')
    if state.task_state != gm.TASK_COMPLETED:
        active = {key: step.status for key, step in state.steps.items() if step.status != 'PENDING'}
        raise ValueError(f'Qualification task is unfinished (state={state.task_state}, '
                         f'blocks={state.inhibit}, steps={active})')
    if (state.mode != gm.MODE_DEVELOPMENT_MIXED
            or not {(kind, gm.PROVENANCE_LIVE) for kind in gm.OPENABLE_LIVE_KINDS} <= set(state.evidence_used)
            or any(provenance != gm.PROVENANCE_LIVE for _, provenance in state.evidence_used)):
        raise ValueError('Qualification requires live evidence for every handoff boundary')
    _, grants = _exact_motion(draft, state, draft['assignment_record'][task_id])
    capture_path = config['outputs']['k0_observations']
    if not capture_path:
        raise ValueError('The qualification run does not contain an independent K0 recording')
    capture = Path(capture_path).resolve(strict=True)
    if output_dir not in capture.parents:
        raise ValueError('Use the K0 recording from the isolated qualification run')
    digest = _sha256(capture)
    if not set(grants) <= _observed_successes(capture, digest, state.assignment.manipulator_robot_id, grants):
        raise ValueError('Independent K0 recording lacks the four required C4 successes')
    _write(output, {'scope': 'gazebo', 'result': 'VERIFIED', 'evidence_id': 'k0-' + str(uuid4()),
                    'draft_sha256': qualification['draft_sha256'], 'k0_sha256': digest,
                    'verified_execution_ids': sorted(grants)})
    return {'verification': str(output), 'capture': str(capture)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    setup = commands.add_parser('prepare', help='Create inputs in a new isolated state directory')
    setup.add_argument('source_dir', type=Path)
    setup.add_argument('draft', type=Path)
    setup.add_argument('output_dir', type=Path)
    attest = commands.add_parser('record', help='Record the result of a finished qualification run')
    attest.add_argument('output_dir', type=Path)
    attest.add_argument('configuration', type=Path)
    attest.add_argument('verification', type=Path)
    deploy = commands.add_parser('publish-qualified', help='Publish a completed trial with fresh D4 grants')
    deploy.add_argument('output_dir', type=Path)
    deploy.add_argument('configuration', type=Path)
    deploy.add_argument('transport_session', type=Path)
    deploy.add_argument('recovery_context_id')
    deploy.add_argument('--keystore', type=Path)
    automatic = commands.add_parser('qualify-and-publish', help='Run one isolated trial and publish on success')
    automatic.add_argument('draft', type=Path)
    automatic.add_argument('output_dir', type=Path)
    automatic.add_argument('transport_session', type=Path)
    automatic.add_argument('recovery_context_id')
    automatic.add_argument('--keystore', type=Path)
    automatic.add_argument('--launch-arg', action='append', default=[], metavar='NAME:=VALUE')
    args = parser.parse_args()
    try:
        if args.command == 'prepare':
            result = prepare(args.source_dir, args.draft, args.output_dir)
        elif args.command == 'record':
            result = record(args.output_dir, args.configuration, args.verification)
        elif args.command == 'publish-qualified':
            result = publish_qualified(args.output_dir, args.configuration, args.transport_session,
                                       args.recovery_context_id, args.keystore)
        else:
            result = qualify_and_publish(args)
    except (OSError, KeyError, ValueError, RuntimeError, sqlite3.Error) as error:
        parser.exit(2, f'{error}\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


def transport_source(session_file):
    _, session = _read(session_file)
    if session.get('workflow') != 'intake-transport' or session_file.parent.parent.name != 'sessions':
        raise ValueError('Use the session.json of a prepared intake transport')
    return session_file.resolve().parents[2]


def qualify_and_publish(args):
    from run_gazebo_team_session import run

    trial = args.output_dir.resolve()
    source = transport_source(args.transport_session.resolve(strict=True))
    prepare(source, args.draft, trial)
    if run(trial, args.launch_arg, workflow='intake-qualify') != 0:
        raise RuntimeError(f'Qualification did not complete; see the saved session in {trial}')
    configurations = list(trial.glob('run-*/configuration.json'))
    if len(configurations) != 1:
        raise ValueError(f'Expected one configuration from the isolated qualification in {trial}')
    return publish_qualified(trial, configurations[0], args.transport_session, args.recovery_context_id,
                             args.keystore)


def publish_qualified(output_dir, configuration, transport_session, recovery_context_id, keystore):
    from tempfile import TemporaryDirectory
    from prepare_gazebo_intake_budgets import match_grants, query, renewed_draft, task_executions

    trial = output_dir.resolve()
    manifest = _read(trial / 'qualification.json')[1]
    source = Path(manifest['source_state_dir']).resolve(strict=True)
    if transport_source(transport_session.resolve(strict=True)) != source:
        raise ValueError('Use the transport session opened for the qualified intake ledger')
    task_id = manifest['task_id']
    state, dispatched = _load_task(source / 'd2.sqlite', task_id)
    if not (pristine_intake(state, dispatched) or not dispatched and spare_waiting_for_inputs(state)):
        raise ValueError('The source task can no longer take the qualified inputs')
    original = trial / 'qualification-draft.json'
    _, draft = _read(original)
    assignment = draft['assignment_record'][task_id]
    _exact_motion(draft, state, assignment)
    descriptor = {'assignment_record': draft['assignment_record'], 'handoff_steps': []}
    from ax_fleet_manager.execution_ids import INTAKE_ACTION_GROUPS

    for (step, operation), (parent, children) in zip(INTAKE_ACTION_GROUPS,
                                                   intake_action_executions(state.spec.root_execution_id)):
        descriptor['handoff_steps'].append({'step': step, 'execution_ids': {
            operation: parent, 'PICK': children[0], 'PLACE': children[1]}})
    with TemporaryDirectory(prefix='publish-intake-') as temporary:
        folder = Path(temporary)
        verification = trial / f'verification-{uuid4().hex}.json'
        evidence = record(trial, configuration, verification)
        task_id, children = task_executions(descriptor)
        grants = match_grants(query(task_id, recovery_context_id, transport_session, keystore),
                              children, recovery_context_id)
        ready = folder / 'transport-draft.json'
        _write(ready, renewed_draft(draft, descriptor, grants))
        installed = publish(ready, verification, Path(evidence['capture']), source / 'intake_bundle',
                            qualified_draft=original)
        return {**installed, **evidence}


if __name__ == '__main__':
    main()
