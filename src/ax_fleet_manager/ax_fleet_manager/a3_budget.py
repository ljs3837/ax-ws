"""Bind issued C4 budget grants to the two A3 handoff requests."""

from sys import float_info


def check_handoff_budgets(step_bindings, budgets_by_parent):
    """Return the unique grant ID that covers each planned initial C4 execution."""
    if set(budgets_by_parent) != {parent for parent, _ in step_bindings}:
        raise ValueError('Budget records do not match the parent A3 executions')
    owners = set()
    child_grants = {}
    all_children = {child for _, children in step_bindings for child in children}
    for parent, children in step_bindings:
        required = set(children)
        grants = budgets_by_parent[parent]
        if not isinstance(grants, list) or not grants:
            raise ValueError(f'An issued C4 budget is required for {parent}')
        for grant in grants:
            if not isinstance(grant, dict):
                raise ValueError(f'Invalid C4 budget for {parent}')
            identifier = grant.get('budget_grant_id')
            allowed = grant.get('allowed_execution_ids')
            attempts, seconds = grant.get('granted_attempts'), grant.get('time_budget_s')
            if (grant.get('kind') != 'GRASP_ATTEMPT' or not isinstance(identifier, str)
                    or not identifier or identifier in owners or not isinstance(allowed, list)
                    or not all(isinstance(child, str) and child for child in allowed)
                    or len(allowed) != len(set(allowed))
                    or type(attempts) is not int or not 0 < attempts < 2**32
                    or type(seconds) not in (int, float) or not 0 < seconds <= float_info.max):
                raise ValueError(f'Invalid or reused C4 budget for {parent}')
            armed = set(allowed) & all_children
            if (not armed or not armed <= required or armed & child_grants.keys()
                    or len(armed) > attempts):
                raise ValueError(f'Budget has conflicting or insufficient C4 scope for {parent}')
            owners.add(identifier)
            child_grants.update(dict.fromkeys(armed, identifier))
        if not required <= child_grants.keys():
            raise ValueError(f'Incomplete C4 budget for {parent}')
    return child_grants


def bind_action_grants(step_bindings, grants_by_child):
    budgets = {}
    for parent, children in step_bindings:
        unique = {}
        for child in children:
            grant = grants_by_child[child]
            if not isinstance(grant, dict) or not isinstance(grant.get('budget_grant_id'), str):
                raise ValueError(f'Malformed grant for C4 execution {child}')
            identifier = grant['budget_grant_id']
            allowed = grant.get('allowed_execution_ids')
            if (not isinstance(allowed, list) or child not in allowed
                    or unique.setdefault(identifier, grant) != grant):
                raise ValueError(f'Conflicting grant for C4 execution {child}')
        budgets[parent] = list(unique.values())
    check_handoff_budgets(step_bindings, budgets)
    return budgets
