"""Publish a verified Gazebo handoff bundle to the local development consumers."""

import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile


def bundle_paths(directory):
    return {'intake_assignments_file': directory / 'assignments.json',
            'a3_goal_inputs_file': directory / 'a3-inputs.json',
            'c4_verified_trajectories_file': directory / 'trajectories.json'}


def _sync_directory(directory):
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def initialize_bundle(directory):
    """Start with no executable trajectories or assignments. Preserve installed evidence."""
    directory.mkdir(parents=True, exist_ok=True)
    paths = bundle_paths(directory)
    with (directory / '.bundle.lock').open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for key in ('c4_verified_trajectories_file', 'a3_goal_inputs_file', 'intake_assignments_file'):
            path = paths[key]
            if path.exists():
                continue
            value = {'approved': True, 'executions': {}} if key == 'c4_verified_trajectories_file' else {}
            with _staged(path, value, 256 * 1024) as temporary:
                temporary.replace(path)
        _sync_directory(directory)
    return paths


def _read(path):
    limit = 2 * 1024 * 1024
    with path.open('rb') as stream:
        raw = stream.read(limit + 1)
    if len(raw) > limit:
        raise ValueError(f'Bundle file exceeds its byte limit: {path}')
    value = json.loads(raw)
    if not isinstance(value, dict):
        raise ValueError(f'Bundle file must contain an object: {path}')
    return raw, value


def _merge(current, additions):
    if not isinstance(additions, dict):
        raise ValueError('Expected a dictionary keyed by execution or task ID')
    for identifier, item in additions.items():
        if not identifier or not isinstance(item, dict):
            raise ValueError('Empty identifier or malformed bundle item')
        if identifier in current and current[identifier] != item:
            raise ValueError(f'Published entry cannot be replaced: {identifier}')
    return {**current, **additions}


def _merge_assignments(current, additions):
    normal, replacements = {}, {}
    for task_id, record in additions.items():
        generation = record.get('assignment_generation')
        if generation is None:
            normal[task_id] = record
            continue
        if (type(generation) is not int or generation < 2 or not record.get('assignment_id')
                or type(record.get('task_revision')) is not int):
            raise ValueError('Replacement preparation requires its recorded generation and task revision')
        replacements.setdefault(task_id, {})[str(record['task_revision'])] = record
    merged = _merge(current, normal)
    if replacements:
        known = dict(merged.get('@replacements', {}))
        for task_id, revisions in replacements.items():
            known[task_id] = _merge(known.get(task_id, {}), revisions)
        merged['@replacements'] = known
    return merged


@contextmanager
def _staged(path, value, limit):
    raw = (json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n').encode('utf-8')
    if len(raw) > limit:
        raise ValueError(f'Updated bundle exceeds the runtime byte limit: {path}')
    temporary = None
    try:
        with NamedTemporaryFile(mode='wb', dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        yield temporary
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _observed_successes(capture_path, expected_hash, robot, expected_grants):
    digest = hashlib.sha256()
    attempts = {}
    goals_by_execution = {}
    completed = set()
    conflicts = set()
    with capture_path.open('rb') as stream:
        for raw in stream:
            digest.update(raw)
            event = json.loads(raw)
            key = event.get('goal_uuid')
            if event.get('robot') != robot or not isinstance(key, str) or re.fullmatch(r'[0-9a-f]{32}', key) is None:
                continue
            if event.get('kind') == 'c4_attempt':
                execution = event.get('execution_id')
                if (isinstance(execution, str) and execution and event.get('attempt_kind') == 'GRASP_ATTEMPT'
                        and event.get('attempt_index') == 0):
                    if key in attempts and attempts[key] != execution:
                        conflicts.add(key)
                    if execution in expected_grants and event.get('grant_id') != expected_grants[execution]:
                        conflicts.add(key)
                    attempts[key] = execution
                    goals_by_execution.setdefault(execution, set()).add(key)
            elif event.get('kind') == 'c4':
                if event.get('status') == 4:
                    completed.add(key)
                elif event.get('status') in (5, 6):
                    conflicts.add(key)
    if digest.hexdigest() != expected_hash:
        raise ValueError('Independent K0 recording does not match the verification record')
    return {attempts[key] for key in completed.intersection(attempts) - conflicts
            if goals_by_execution[attempts[key]] == {key}}


def _motion_binding(draft):
    geometry = {**draft, 'a3_goal_inputs': {
        parent: {key: value for key, value in goal.items() if key != 'budgets'}
        for parent, goal in draft['a3_goal_inputs'].items()}}
    return json.dumps(geometry, sort_keys=True, separators=(',', ':'), allow_nan=False)


def publish(draft_file, verification_file, capture_file, directory, *, qualified_draft=None):
    from ax_fleet_manager.a3_budget import check_handoff_budgets
    from ax_fleet_manager.execution_ids import intake_action_executions

    raw, draft = _read(draft_file)
    qualified_raw, qualified = (raw, draft) if qualified_draft is None else _read(qualified_draft)
    _, verification = _read(verification_file)
    catalog = draft['c4_trajectory_catalog']
    if (draft.get('simulation_only') is not True or catalog.get('approved') is not False
            or verification.get('scope') != 'gazebo'
            or verification.get('draft_sha256') != hashlib.sha256(qualified_raw).hexdigest()
            or _motion_binding(draft) != _motion_binding(qualified)
            or verification.get('result') != 'VERIFIED'
            or not isinstance(verification.get('evidence_id'), str) or not verification['evidence_id'].strip()):
        raise ValueError('Expected independent Gazebo verification linked to the exact unapproved draft')
    entries = catalog['executions']
    permitted = verification['verified_execution_ids']
    if (not isinstance(permitted, list) or not all(isinstance(value, str) for value in permitted)
            or len(permitted) != len(set(permitted)) or set(entries) != set(permitted)
            or len(entries) != 4 or len(draft['assignment_record']) != 1 or len(draft['a3_goal_inputs']) != 2):
        raise ValueError('Verification, C4 trajectories and the prepared A3 task are inconsistent')
    assignment = next(iter(draft['assignment_record'].values()))
    bindings = intake_action_executions(assignment['root_execution_id'])
    live_grants = check_handoff_budgets(bindings, {parent: row['budgets']
                                                 for parent, row in draft['a3_goal_inputs'].items()})
    qualified_grants = check_handoff_budgets(bindings, {parent: row['budgets']
                                                      for parent, row in qualified['a3_goal_inputs'].items()})
    if set(entries) != set(live_grants):
        raise ValueError('The C4 execution IDs must match both A3 requests for this task')
    if qualified_draft is not None and set(live_grants.values()) & set(qualified_grants.values()):
        raise ValueError('Transport needs grants separate from the verification grants')
    if not set(entries) <= _observed_successes(capture_file, verification.get('k0_sha256'),
                                               assignment['manipulator_robot_id'], qualified_grants):
        raise ValueError('K0 did not independently observe all four successful C4 executions')
    directory.mkdir(parents=True, exist_ok=True)
    paths = bundle_paths(directory)
    assignments_path = paths['intake_assignments_file']
    goals_path = paths['a3_goal_inputs_file']
    trajectories_path = paths['c4_verified_trajectories_file']
    with (directory / '.bundle.lock').open('a+b') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        assignments = _read(assignments_path)[1] if assignments_path.exists() else {}
        goals = _read(goals_path)[1] if goals_path.exists() else {}
        trajectories = _read(trajectories_path)[1] if trajectories_path.exists() else {
            'approved': True, 'executions': {}}
        if trajectories.get('approved') is not True:
            raise ValueError('Destination catalog must already be a verified development catalog')
        updated = (
            (trajectories_path, {**trajectories, 'executions': _merge(trajectories['executions'], entries)},
             512 * 1024),
            (goals_path, _merge(goals, draft['a3_goal_inputs']), 256 * 1024),
            (assignments_path, _merge_assignments(assignments, draft['assignment_record']), 256 * 1024),
        )
        # Publish the assignment after its prerequisites have been prepared and published.
        with (_staged(*updated[0]) as trajectory_file,
              _staged(*updated[1]) as goals_file,
              _staged(*updated[2]) as assignments_file):
            trajectory_file.replace(trajectories_path)
            goals_file.replace(goals_path)
            _sync_directory(directory)
            assignments_file.replace(assignments_path)
            _sync_directory(directory)
    return {'intake_assignments_file': str(assignments_path), 'a3_goal_inputs_file': str(goals_path),
            'c4_verified_trajectories_file': str(trajectories_path),
            'gazebo_verification_evidence': verification['evidence_id']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('draft', type=Path)
    parser.add_argument('verification', type=Path)
    parser.add_argument('capture', type=Path, help='Independent K0 JSONL capture')
    parser.add_argument('output', type=Path)
    parser.add_argument('--qualified-draft', type=Path, help='Original recorded draft when only issued budgets changed')
    args = parser.parse_args()
    print(json.dumps(publish(args.draft, args.verification, args.capture, args.output.resolve(),
                             qualified_draft=args.qualified_draft), indent=2))


if __name__ == '__main__':
    main()
