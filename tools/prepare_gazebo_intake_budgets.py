"""Read issued D4 grants for one Gazebo intake task without reserving attempts."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from uuid import uuid4

from ax_fleet_manager.a3_budget import bind_action_grants
from gazebo_session_environment import use_session


def task_executions(descriptor):
    records = descriptor['assignment_record']
    if len(records) != 1:
        raise ValueError('The intake descriptor must bind one task')
    children = [identifiers[operation]
                for row in descriptor['handoff_steps'] for identifiers in (row['execution_ids'],)
                for operation in ('PICK', 'PLACE')]
    if len(children) != 4 or len(set(children)) != 4 or not all(children):
        raise ValueError('The intake descriptor must include four distinct C4 executions')
    return next(iter(records)), children


def renewed_draft(draft, descriptor, grants):
    if (draft.get('simulation_only') is not True or draft['c4_trajectory_catalog'].get('approved') is not False
            or draft['assignment_record'] != descriptor['assignment_record']):
        raise ValueError('Budget replacement requires a draft for the exact queued task')
    bindings = []
    for row in descriptor['handoff_steps']:
        values = row['execution_ids']
        parents = set(values) - {'PICK', 'PLACE'}
        if len(parents) != 1:
            raise ValueError('Each handoff step needs one A3 execution')
        bindings.append((values[next(iter(parents))], [values['PICK'], values['PLACE']]))
    budget_by_parent = bind_action_grants(bindings, grants)
    inputs = draft['a3_goal_inputs']
    if set(inputs) != set(budget_by_parent):
        raise ValueError('Draft and descriptor A3 executions differ')
    return {**draft, 'a3_goal_inputs': {parent: {**entry, 'budgets': budget_by_parent[parent]}
                                      for parent, entry in inputs.items()}}


def match_grants(response, children, recovery_context):
    if not response.found or response.frozen or response.reason_code != 'OK':
        raise ValueError(f'D4 budget is unavailable for preparation: {response.reason_code}')
    if (len(response.grants) != len(response.used_attempts)
            or len(response.grants) != len(response.uncertain_attempts)
            or len(response.grants) != len(response.used_time_s)):
        raise ValueError('D4 returned incompatible budget accounting arrays')
    allowances = {}
    matches = {child: [] for child in children}
    for grant, used, uncertain, elapsed in zip(response.grants, response.used_attempts,
                                               response.uncertain_attempts, response.used_time_s):
        identifier = grant.budget_grant_id
        if (grant.kind != 'GRASP_ATTEMPT' or not identifier
                or grant.recovery_context_id != recovery_context or uncertain
                or used or grant.granted_attempts <= 0 or not math.isfinite(grant.time_budget_s)
                or grant.time_budget_s <= 0 or elapsed != 0):
            continue
        if identifier in allowances:
            raise ValueError(f'D4 returned duplicate grant {identifier}')
        allowances[identifier] = grant.granted_attempts - used
        value = {
            'budget_grant_id': identifier, 'recovery_context_id': grant.recovery_context_id,
            'kind': grant.kind, 'granted_attempts': grant.granted_attempts,
            'allowed_execution_ids': list(grant.allowed_execution_ids), 'time_budget_s': grant.time_budget_s,
        }
        for child in grant.allowed_execution_ids:
            if child in matches:
                matches[child].append(value)
    if any(len(values) != 1 for values in matches.values()):
        raise ValueError('Each C4 execution needs one unambiguous issued grant')
    selected = {child: values[0] for child, values in matches.items()}
    source = {selected[child]['budget_grant_id'] for child in children[:2]}
    destination = {selected[child]['budget_grant_id'] for child in children[2:]}
    if source & destination:
        raise ValueError('Separate grant accounting is required for load and unload actions')
    demand = Counter(grant['budget_grant_id'] for grant in selected.values())
    if any(count > allowances[key] for key, count in demand.items()):
        raise ValueError('Issued grants do not cover the four initial action attempts')
    return selected


def query(task_id, recovery_context, session_file, keystore):
    use_session(session_file, keystore=keystore, enclave='/ax/team_sim/operator' if keystore else None)

    import rclpy
    from rclpy.node import Node
    from ax_interfaces.srv import QueryBudget

    rclpy.init(args=[])
    # The existing Gazebo operator enclave authorizes this read-only service client.
    node = Node('ax_gazebo_agent_operator', start_parameter_services=False)
    try:
        client = node.create_client(QueryBudget, '/ax/dev/team_sim/agent/query_budget')
        if not client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('The session does not provide D4 budget lookup')
        request = QueryBudget.Request(request_id='req-' + uuid4().hex, task_id=task_id,
                                      recovery_context_id=recovery_context)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        if not future.done():
            client.remove_pending_request(future)
            raise RuntimeError('D4 budget lookup timed out')
        return future.result()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('descriptor', type=Path)
    parser.add_argument('session', type=Path)
    parser.add_argument('recovery_context_id')
    parser.add_argument('--keystore', type=Path)
    parser.add_argument('--draft', type=Path, help='Output the same motion draft with newly issued budgets')
    args = parser.parse_args()
    descriptor = json.loads(args.descriptor.read_text(encoding='utf-8'))
    task, children = task_executions(descriptor)
    response = query(task, args.recovery_context_id, args.session, args.keystore)
    grants = match_grants(response, children, args.recovery_context_id)
    output = renewed_draft(json.loads(args.draft.read_text(encoding='utf-8')), descriptor, grants) if args.draft else grants
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
