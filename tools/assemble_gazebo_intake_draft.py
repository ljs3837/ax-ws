"""Assemble read-only preparation data for a single Gazebo intake task."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from ax_fleet_manager.a3_budget import bind_action_grants
from ax_fleet_manager.execution_ids import INTAKE_ACTION_GROUPS, intake_action_executions, make_execution_id
from plan_gazebo_arm_path import plan_candidate, plan_execution, plan_geometry_draft


def _pose_stamped(target, stamp_ns):
    seconds, nanos = divmod(stamp_ns, 10**9)
    return {'header': {'frame_id': target['frame_id'], 'stamp': {'sec': seconds, 'nanosec': nanos}},
            'pose': {'position': dict(zip('xyz', target['position'])),
                     'orientation': dict(zip('xyzw', target['orientation']))}}


def _execution_inputs(request, assignment, operation, execution_id):
    if (request.get('simulation_only') is not True
            or request.get('robot_id') != assignment['manipulator_robot_id']
            or request.get('execution') != {'execution_id': execution_id, 'operation': operation,
                                            'object_id': assignment['object_id']}):
        raise ValueError(f'Planning input does not belong to the assigned {operation} execution')
    stamp_ns = request.get('target_stamp_ns')
    if 'candidate_geometry_draft' in request:
        stamp_ns = request['candidate_geometry_draft']['stamp_ns']
    candidates = request.get('candidate_snapshot')
    if candidates is not None:
        found = [item['tool_target']['header']['stamp'] for group in candidates['candidate_sets']
                 if group['object_id'] == assignment['object_id'] and group['robot_id'] == request['robot_id']
                 and group['scene_revision'] == request['scene_revision']
                 and group['constraint_version'] == request['constraint_version']
                 for item in group['candidates'] if item['candidate_id'] == request['candidate_id']]
        if len(found) != 1:
            raise ValueError('Expected one observation stamp for the selected C3 target')
        observed_stamp = found[0]['sec'] * 10**9 + found[0]['nanosec']
        if stamp_ns is not None and stamp_ns != observed_stamp:
            raise ValueError('Prepared stamp differs from the candidate stamp')
        stamp_ns = observed_stamp
    if type(stamp_ns) is not int or stamp_ns <= 0:
        raise ValueError('Exact ROS target stamp required')
    if 'candidate_geometry_draft' in request:
        result = plan_geometry_draft(request)
    elif {'candidate', 'candidate_snapshot'} & request.keys():
        result = plan_candidate(request)
    else:
        result = plan_execution(request)
    return result, stamp_ns


def assemble(task, planning_inputs, grants):
    assignments = task['assignment_record']
    if len(assignments) != 1:
        raise ValueError('An intake draft describes one queued task')
    assignment = next(iter(assignments.values()))
    root = assignment['root_execution_id']
    poses, entries, records = {}, {}, {}
    budget_by_parent = bind_action_grants(intake_action_executions(root), grants)
    for step, operation in INTAKE_ACTION_GROUPS:
        parent = make_execution_id(root, step, operation, 0)
        local_input = {'budgets': budget_by_parent[parent]}
        for stage, pose_field in (('PICK', 'pick_pose'), ('PLACE', 'place_pose')):
            child = make_execution_id(root, step, stage, 0)
            result, stamp = _execution_inputs(planning_inputs[child], assignment, stage, child)
            entry = result['executions'][child]
            on_cargo = (step == 'load_pick_and_stow' and stage == 'PLACE'
                        or step == 'unload_place' and stage == 'PICK')
            expected_frame = f'{assignment["transporter_robot_id"]}/cargo_link' if on_cargo else 'map'
            if (entry['target']['frame_id'] != expected_frame or 'base_anchor' not in entry
                    or entry.get('peer_anchor', {}).get('robot_id') != assignment['transporter_robot_id']):
                raise ValueError('A3 requires the assigned cargo frame and both verified map-frame anchors')
            local_input[pose_field] = _pose_stamped(entry['target'], stamp)
            entries[child] = entry
            records[child] = {key: result[key] for key in
                              ('candidate_id', 'screening', 'post_contact_screening', 'scene_evidence')}
            if 'geometry_evidence' in result:
                records[child]['geometry_evidence'] = result['geometry_evidence']
        poses[parent] = local_input
    return {'simulation_only': True, 'assignment_record': assignments,
            'a3_goal_inputs': poses, 'c4_trajectory_catalog': {'approved': False, 'executions': entries},
            'screening': records}


def read_planning_inputs(path, task):
    if not path.is_dir():
        return json.loads(path.read_text(encoding='utf-8'))
    requests = {}
    for step in task['handoff_steps']:
        for operation in ('PICK', 'PLACE'):
            capture = path / f'{step["step"]}-{operation.lower()}.json'
            identifier = step['execution_ids'][operation]
            requests[identifier] = json.loads(capture.read_text(encoding='utf-8'))
    return requests


def capture_planning_inputs(batch_file, task_file, task, output_dir):
    batch = json.loads(batch_file.read_text(encoding='utf-8'))
    expected = {f'{row["step"]}-{operation.lower()}': (row['step'], operation)
                for row in task['handoff_steps'] for operation in ('PICK', 'PLACE')}
    if not isinstance(batch, dict) or batch.keys() != expected.keys():
        raise ValueError('Capture batch must provide one profile and session for every handoff stage')
    directory = batch_file.resolve().parent
    script = Path(__file__).with_name('capture_gazebo_arm_scene.py').resolve()
    for name, (step, operation) in expected.items():
        entry = batch[name]
        profile = (directory / entry['profile']).resolve(strict=True)
        session = (directory / entry['session']).resolve(strict=True)
        command = [sys.executable, str(script), str(profile), '--session-file', str(session),
                   '--task', str(task_file.resolve()), '--step', step, '--operation', operation,
                   '--output-dir', str(output_dir)]
        for field, flag in (('simulation_manifest', '--simulation-manifest'), ('keystore', '--keystore')):
            if entry.get(field):
                command.extend((flag, str((directory / entry[field]).resolve(strict=True))))
        if entry.get('timeout_s') is not None:
            command.extend(('--timeout', str(entry['timeout_s'])))
        subprocess.run(command, stdout=sys.stderr, check=True)
    return read_planning_inputs(output_dir, task)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('task', type=Path, help='JSON from describe_intake_handoff.py')
    parser.add_argument('planning_inputs', type=Path, help='Planning requests JSON or directory of step-operation captures')
    parser.add_argument('grants', type=Path, nargs='?', help='Already-issued budget grant by C4 child execution ID')
    parser.add_argument('--session', type=Path, help='Query issued D4 grants in this isolated session')
    parser.add_argument('--recovery-context')
    parser.add_argument('--keystore', type=Path)
    parser.add_argument('--capture-scenes', action='store_true',
                        help='Read planning_inputs as a batch of four staged scene profiles and sessions')
    args = parser.parse_args()
    task = json.loads(args.task.read_text(encoding='utf-8'))
    if args.grants:
        if any((args.session, args.recovery_context, args.keystore)):
            parser.error('Supply an issued grant file or D4 query settings')
    elif not (args.session and args.recovery_context):
        parser.error('D4 queries require --session and --recovery-context')
    with ExitStack() as resources:
        if args.capture_scenes:
            output_dir = resources.enter_context(TemporaryDirectory(prefix='intake-captures-'))
            requests = capture_planning_inputs(args.planning_inputs, args.task, task, Path(output_dir))
        else:
            requests = read_planning_inputs(args.planning_inputs, task)
        if args.grants:
            grants = json.loads(args.grants.read_text(encoding='utf-8'))
        else:
            from prepare_gazebo_intake_budgets import match_grants, query, task_executions

            task_id, children = task_executions(task)
            response = query(task_id, args.recovery_context, args.session, args.keystore)
            grants = match_grants(response, children, args.recovery_context)
        draft = assemble(task, requests, grants)
    print(json.dumps(draft, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
