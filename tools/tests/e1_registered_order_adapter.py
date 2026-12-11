"""Deterministic E1 adapter for a Gazebo wiring check without an LLM."""

import json
import sys

QUEUED = 1  # GroupTaskStatus.QUEUED in the JSON snapshot.


def registered_order_draft(snapshot_id, team_id, first, second, template):
    first_end = [f'{first["task_id"]}.{step["step_key"]}' for step in template if step['terminal']]
    rows = []
    for task in (first, second):
        task_id = task['task_id']
        for step in template:
            cross = first_end if task is second and not step['depends_on'] else []
            location = task[f'{step["location"].lower()}_location_id']
            rows.append(dict(task_id=task_id, step_key=f'{task_id}.{step["step_key"]}',
                             depends_on=[f'{task_id}.{key}' for key in step['depends_on']] + cross,
                             operation=step['operation'], robot_role=step['robot_role'], robot_id='',
                             object_id=task['object_id'], location_id=location, preconditions=[],
                             on_failure='FAIL_TERMINATE', terminal=task is second and step['terminal']))
    return dict(decision='PLAN', snapshot_id=snapshot_id, team_id=team_id,
                task_ids=[first['task_id'], second['task_id']], steps=rows,
                explanation='Gazebo fixture: finish the first registered task before starting the second')


def main():
    request = json.load(sys.stdin)
    context, snapshot = request['context'], request['snapshot']
    tasks = sorted((task for task in snapshot['tasks'] if task['task_id'] in context['tasks']
                    and task['state'] == QUEUED
                    and not task['manipulator_robot_id'] and not task['transporter_robot_id']),
                   key=lambda task: task['task_id'])
    if len(tasks) >= 2 and context['registered_transfer_steps']:
        draft = registered_order_draft(snapshot['snapshot_id'], context['team_id'], tasks[0], tasks[1],
                                      context['registered_transfer_steps'])
    else:
        draft = dict(decision='NO_ACTION', snapshot_id=snapshot['snapshot_id'],
                     explanation='Gazebo fixture requires two queued registered tasks')
    print(json.dumps(draft))


if __name__ == '__main__':
    main()
