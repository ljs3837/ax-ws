"""Constrained local ordering for registered transfers. No command or actuator access."""
import argparse
import json
import sys
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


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
                explanation='Complete the first registered transfer before starting the second')


def choose_local(priorities, port):
    """Only the two integer priorities are disclosed to a loopback llama.cpp server."""
    prompt = (f'Two approved queued transfers. A priority {priorities[0]}, B priority {priorities[1]}. '
              'Larger priority goes first. On ties prefer A. N for no action. First job:')
    data = json.dumps(dict(prompt=prompt, grammar='root ::= [ABN]', temperature=0,
                           n_predict=1, cache_prompt=True)).encode()
    request = Request(f'http://127.0.0.1:{port}/completion', data=data,
                      headers={'Content-Type': 'application/json'})
    with build_opener(NoRedirect, ProxyHandler({})).open(request, timeout=1.1) as reply:
        result = json.loads(reply.read(65537))
    return result.get('content')


def propose(request, choose):
    ctx, snapshot = request['context'], request['snapshot']
    sid = snapshot['snapshot_id']

    def skip(reason):
        return dict(decision='NO_ACTION', snapshot_id=sid, explanation=reason)

    if (ctx.get('usable') is not True or sid != ctx['snapshot_id']
            or not ctx.get('registered_transfer_steps') or snapshot.get('open_failures')):
        return skip('No usable registered transfer snapshot')
    tasks = [t for t in snapshot['tasks'] if t['task_id'] in ctx['tasks']
             and t['team_id'] == ctx['team_id'] and t['state'] == 1
             and not t['manipulator_robot_id'] and not t['transporter_robot_id']
             and not t['hold_ids'] and not t['deferred']
             and t['object_id'] == ctx['tasks'][t['task_id']]['object_id']
             and t['source_location_id'] in ctx['locations']
             and t['destination_location_id'] in ctx['locations']]
    if (len(tasks) != 2 or tasks[0]['task_id'] == tasks[1]['task_id']
            or tasks[0]['object_id'] == tasks[1]['object_id']
            or not all(type(t['priority']) is int and 1 <= t['priority'] <= 9 for t in tasks)):
        return skip('Need two distinct eligible queued transfers with known priorities')
    tasks.sort(key=lambda t: t['task_id'])
    priorities = [t['priority'] for t in tasks]
    try:
        choice = choose(priorities)
    except (OSError, ValueError, AttributeError, TypeError):
        return skip('Local model unavailable')
    if choice not in ('A', 'B'):
        return skip('No valid ordering returned')
    if choice == 'B':
        tasks.reverse()
    if tasks[0]['priority'] < tasks[1]['priority']:
        return skip('Priority conflict')
    draft = registered_order_draft(sid, ctx['team_id'], *tasks, ctx['registered_transfer_steps'])
    draft['explanation'] = f'Local model selected {choice} first. Complete both registered transfers in sequence.'
    return draft


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535:
        parser.error('Expected a local unprivileged port')
    print(json.dumps(propose(json.load(sys.stdin), lambda values: choose_local(values, args.port))))


if __name__ == '__main__':
    main()
