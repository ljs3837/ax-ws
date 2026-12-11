"""Describe the exact inputs a prepared Gazebo intake task needs, without modifying D2."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

from ax_fleet_manager import group_model as gm
from ax_fleet_manager.inventory import parse_catalog
from ax_fleet_manager.runtime import pristine_intake, spare_waiting_for_inputs
from ax_fleet_manager.task_store import state_from_dict


def intake_states(connection):
    for raw, in connection.execute('SELECT state_json FROM tasks ORDER BY rowid'):
        state = state_from_dict(json.loads(raw))
        if state.spec.input_source_id.startswith(('d2_receipt:', 'd2_register:')):
            yield state


def describe_queue(connection, diagnostics):
    result = []
    for state in intake_states(connection):
        spec = state.spec
        assignment = state.assignment
        result.append({'task_id': spec.task_id, 'object_id': spec.object_id,
                       'source': spec.source_location_id, 'destination': spec.destination_location_id,
                       'state': state.task_state, 'task_revision': spec.task_revision,
                       'map_revision': spec.map_revision,
                       'robots': list(assignment.robots()) if assignment else [],
                       'waiting': diagnostics.get('intake_waiting', {}).get(spec.task_id, ''),
                       'waiting_for_source_surface': spec.task_id in diagnostics.get('intake_waiting_for_source_surface', []),
                       'inhibit': state.inhibit, 'holds': state.hold_ids,
                       'steps': {key: value.status for key, value in state.steps.items()}})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('task_id', nargs='?')
    parser.add_argument('manipulator', nargs='?', choices=('robot_1', 'robot_3'))
    parser.add_argument('transporter', nargs='?', choices=('robot_2', 'robot_4'))
    parser.add_argument('--list', action='store_true', help='Show the current intake queue and step status')
    parser.add_argument('--diagnostics', type=Path, help='Optional d2-live.json from the same run')
    parser.add_argument('--intake-file', type=Path, help='Include registered stop poses from this intake catalog')
    args = parser.parse_args()
    uri = args.store.resolve(strict=True).as_uri() + '?mode=ro'
    with closing(sqlite3.connect(uri, uri=True)) as connection:
        if args.list:
            if any((args.task_id, args.manipulator, args.transporter, args.intake_file)):
                parser.error('--list takes the ledger path and optional diagnostics')
            diagnostics = json.loads(args.diagnostics.read_text(encoding='utf-8')) if args.diagnostics else {}
            print(json.dumps({'diagnostics_unix_s': diagnostics.get('captured_unix_s'),
                              'tasks': describe_queue(connection, diagnostics)}, ensure_ascii=False, indent=2))
            return
        if not all((args.task_id, args.manipulator, args.transporter)):
            parser.error('Provide the task ID and both robot IDs, or use --list')
        connection.execute('BEGIN')
        row = connection.execute('SELECT state_json FROM tasks WHERE task_id = ?',
                                 (args.task_id,)).fetchone()
        dispatched = connection.execute('SELECT 1 FROM dispatches WHERE task_id=? LIMIT 1',
                                        (args.task_id,)).fetchone()
    if row is None:
        parser.error('Task is absent from the D2 store')
    state = state_from_dict(json.loads(row[0]))
    spec = state.spec
    spare = not dispatched and spare_waiting_for_inputs(state)
    if not pristine_intake(state, dispatched) and not spare:
        parser.error('Task must be an unassigned queued intake without prior commands or a hold')
    record = {key: getattr(spec, key) for key in
              ('root_execution_id', 'task_revision', 'map_revision', 'object_id')}
    record.update(manipulator_robot_id=args.manipulator, transporter_robot_id=args.transporter)
    if spare:
        if state.assignment.robots() != (args.manipulator, args.transporter):
            parser.error('The robot pair must match the recorded replacement assignment')
        record.update(assignment_id=state.assignment.assignment_id,
                      assignment_generation=state.assignment.assignment_generation)
    execution_ids = []
    for step in spec.steps:
        if step.operation not in ('PICK_AND_STOW', 'UNLOAD_AND_PLACE'):
            continue
        ids = {op: gm.make_execution_id(spec.root_execution_id, step.step_key, op, 0)
               for op in (step.operation, 'PICK', 'PLACE')}
        cargo = f'{args.transporter}/cargo_link'
        frames = {'PICK': 'map', 'PLACE': cargo} if step.operation == 'PICK_AND_STOW' else {
            'PICK': cargo, 'PLACE': 'map'}
        execution_ids.append({'step': step.step_key, 'execution_ids': ids, 'target_frames': frames})
    result = {'assignment_record': {args.task_id: record}, 'handoff_steps': execution_ids}
    if args.intake_file:
        config = json.loads(args.intake_file.read_text(encoding='utf-8'))
        catalog = parse_catalog(config['catalog'])
        if spec.map_revision != catalog.map_revision:
            parser.error('Task and selected catalog use a different map revision')
        result['stop_locations'] = {}
        for field in ('source', 'destination'):
            location_id = getattr(spec, f'{field}_location_id')
            location = catalog.get(location_id)
            if location is None or location['location_revision'] != getattr(spec, f'{field}_location_revision'):
                parser.error(f'Task and catalog disagree on {field} location revision')
            result['stop_locations'][field] = {'location_id': location_id,
                                               'revision': location['location_revision'],
                                               'stop_poses': location['stop_poses']}
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
