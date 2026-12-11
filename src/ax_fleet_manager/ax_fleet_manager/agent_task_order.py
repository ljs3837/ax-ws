"""Translate a D4-approved ordering of registered transfers into task start boundaries."""

from collections import defaultdict

from . import group_model as gm


def accepted_task_dependencies(plan, snapshot, states):
    scope = set(plan.task_ids)
    if not scope or len(scope) != len(plan.task_ids) or scope != {row.task_id for row in plan.steps}:
        raise ValueError('AGENT_PLAN_TASK_SCOPE_MISMATCH')
    reported = {}
    for task in snapshot.tasks:
        if task.team_id == plan.team_id and task.task_id in scope:
            if task.task_id in reported:
                raise ValueError('AGENT_PLAN_TASK_STATE_CHANGED')
            reported[task.task_id] = task
    expected = {}
    for task_id in plan.task_ids:
        task, observed = states.get(task_id), reported.get(task_id)
        if (task is None or observed is None or task.spec.team_id != plan.team_id
                or task.spec.object_id != observed.object_id or task.spec.task_revision != observed.task_revision
                or task.spec.schedule_revision != observed.schedule_revision
                or task.task_state != observed.state or observed.deferred or observed.hold_ids
                or task.inhibit or task.cancel_requested):
            raise ValueError('AGENT_PLAN_TASK_STATE_CHANGED')
        expected.update({f'{task_id}.{step.step_key}': (task, step) for step in task.spec.steps})

    rows = {row.step_key: row for row in plan.steps}
    if len(rows) != len(plan.steps) or set(rows) != expected.keys():
        raise ValueError('AGENT_PLAN_REQUIRES_REGISTERED_QUALIFIED_STEPS')
    followed = {key for row in plan.steps for key in row.depends_on}
    if {key for key, row in rows.items() if row.terminal} != rows.keys() - followed:
        raise ValueError('AGENT_PLAN_TERMINAL_MISMATCH')
    dependencies = defaultdict(set)
    start_edges = {}
    for key, row in rows.items():
        task, step = expected[key]
        spec = task.spec
        location = spec.source_location_id if step.location == gm.SOURCE else spec.destination_location_id
        if (row.task_id != spec.task_id or row.object_id != spec.object_id or row.robot_role != step.robot_role
                or row.operation != step.operation or row.preconditions or row.on_failure != 'FAIL_TERMINATE'
                or (row.location_id and row.location_id != location)
                or (row.operation == 'NAVIGATE_TO' and row.location_id != location)
                or (row.robot_id and (task.assignment is None
                                      or task.assignment.robot_for(row.robot_role) != row.robot_id))):
            raise ValueError('AGENT_PLAN_CHANGES_REGISTERED_TRANSFER')
        provided = set(row.depends_on)
        internal = {f'{spec.task_id}.{item}' for item in step.depends_on}
        if len(provided) != len(row.depends_on) or not internal <= provided or not provided <= rows.keys():
            raise ValueError('AGENT_PLAN_DEPENDENCY_MISMATCH')
        for predecessor in provided - internal:
            other, terminal = expected[predecessor]
            if step.depends_on or not terminal.terminal or other.spec.task_id == spec.task_id:
                raise ValueError('AGENT_PLAN_REQUIRES_TASK_BOUNDARY')
            dependencies[spec.task_id].add(other.spec.task_id)
        if not step.depends_on:
            start_edges[key] = {expected[parent][0].spec.task_id for parent in provided - internal}
    for key, predecessors in start_edges.items():
        if predecessors != dependencies.get(expected[key][0].spec.task_id, set()):
            raise ValueError('AGENT_PLAN_REQUIRES_SAME_BOUNDARY_FOR_BOTH_ROLES')
    return dependencies
