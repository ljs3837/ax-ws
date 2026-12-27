"""Exercise Agent messages, D2 ordering, and persistence without commanding a robot."""

from contextlib import closing
from copy import deepcopy
from pathlib import Path
import os
import sqlite3
import sys
from types import SimpleNamespace

from ax_interfaces.msg import (
    AgentDecision, AgentPlan, AgentReceiveState, AgentReceiveStateList, FleetSnapshot,
    GroupTaskStatus, OperationMode, RegisteredLocation, StateMeta,
)
from builtin_interfaces.msg import Time
from rosidl_runtime_py.set_message import set_message_fields

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/ax_e1'))
from planning import validate_draft  # noqa: E402
from local_transfer_order import propose, choose_local  # noqa: E402

from ax_d4.advisory_node import AdvisoryFleet
from ax_d4.w7_shadow import PlanShadowLedger
from ax_fleet_manager.agent_preferences import AgentPreferences
from ax_fleet_manager.agent_task_order import accepted_task_dependencies
from ax_fleet_manager.dev_fixtures import make_assignment, make_spec, standard_plan_dicts
from ax_fleet_manager.group_events import AssignRoles, FailTerminate, StartTask
from ax_fleet_manager.snapshot import task_status_fields

from e1_registered_order_adapter import registered_order_draft
from test_d2_workflow_scenarios import make_scenario


def plan_for(first, second, choose=None):
    tasks = (first, second)
    records = [{key: getattr(task, key) for key in ('task_id', 'object_id', 'source_location_id',
                                                   'destination_location_id')} for task in tasks]
    context = dict(snapshot_id=7, usable=True, team_id=first.team_id,
                   tasks={task.task_id: {'object_id': task.object_id} for task in tasks},
                   locations={location: 'TRANSFER' for task in tasks
                              for location in (task.source_location_id, task.destination_location_id)},
                   robot_roles={}, predicates={})
    if choose is None:
        draft = registered_order_draft(7, first.team_id, *records, standard_plan_dicts())
    else:
        context['registered_transfer_steps'] = standard_plan_dicts()
        for record, task in zip(records, tasks):
            record.update(team_id=task.team_id, state=GroupTaskStatus.QUEUED,
                          priority=task.priority, manipulator_robot_id='', transporter_robot_id='',
                          hold_ids=[], deferred=False)
        draft = propose(dict(context=context, snapshot=dict(snapshot_id=7, tasks=records)), choose)
        assert draft['decision'] == 'PLAN', draft
    fields = validate_draft(draft, context)
    plan = AgentPlan(sender_agent_id='agent_central', agent_session_id='e1-session',
                     agent_receive_generation=9, plan_id='plan-one', plan_revision=1, schema_version=1)
    set_message_fields(plan, {key: value for key, value in fields.items() if key != 'decision'})
    return plan


def evidence(runtime, plan, mode=OperationMode.ASSISTED):
    now = runtime.clock()
    meta = StateMeta(valid=True, revision=1, schema_version=1,
                     source_id='d4_team_advisory', source_session_id='d4-session')
    meta.header.stamp = Time(sec=int(now.sim_time_s))
    snapshot = FleetSnapshot(meta=meta, snapshot_id=plan.snapshot_id,
                             tasks=[GroupTaskStatus(**task_status_fields(state)) for state in runtime.states()])
    snapshot.mode = OperationMode(meta=meta, mode=mode, system_state=OperationMode.SYSTEM_NORMAL)
    snapshot.inventory.locations = [RegisteredLocation(location_id=identifier, purpose='TRANSFER',
                                                        state=RegisteredLocation.AVAILABLE)
                                    for identifier in runtime.registry.locations]
    receivers = AgentReceiveStateList(meta=meta, agents=[AgentReceiveState(
        sender_agent_id=plan.sender_agent_id, agent_receive_generation=9, state=AgentReceiveState.ACTIVE)])
    inputs = AgentPreferences(meta.source_id)
    inputs.observe('snapshot', snapshot, now)
    inputs.observe('receivers', receivers, now)
    inputs.plan(plan, now)
    decisions = []
    with closing(sqlite3.connect(':memory:')) as database:
        database.execute('CREATE TABLE plans (id TEXT PRIMARY KEY, body TEXT, decision INTEGER, reason TEXT)')
        d4 = SimpleNamespace(current=snapshot, current_normal_snapshot=lambda identifier: identifier == 7,
                             shadow=PlanShadowLedger(database),
                             agent_mode=mode, team_id=plan.team_id, generation=9, predicates={}, db=database,
                             decision_pub=SimpleNamespace(publish=decisions.append))
        AdvisoryFleet.on_plan(d4, plan)
    assert len(decisions) == 1
    inputs.decision(decisions[0], now)
    return inputs, snapshot, decisions[0]


def test_approved_standard_order_survives_restart_and_waits_for_success(tmp_path):
    runtime, _, _, _ = make_scenario(tmp_path)
    first = make_spec('task_a', 'box_a')
    second = make_spec('task_b', 'box_b', source_location_id='station_b', destination_location_id='station_c')
    for task in (first, second):
        runtime.admit(task)
    plan = plan_for(first, second)
    inputs, _, decision = evidence(runtime, plan)
    assert decision.decision == AgentDecision.ACCEPTED
    accepted, snapshot = inputs.accepted_plan(runtime.clock())
    deps = accepted_task_dependencies(accepted, snapshot, runtime.registry.states)
    assert dict(deps) == {'task_b': {'task_a'}}
    assert runtime.record_accepted_task_order(deps, plan_id=plan.plan_id, plan_revision=1, snapshot_id=7) == (
        'AGENT_TASK_ORDER_RECORDED')
    assert any(kind == 'AgentTaskOrder' and payload['plan_id'] == plan.plan_id
               for kind, payload in runtime.store.events('task_b'))
    runtime.store.close()

    runtime, _, _, nav = make_scenario(tmp_path)
    assert runtime.registry.states['task_b'].start_after_tasks == ('task_a',)
    runtime.handle('task_a', FailTerminate('failed-first-task'))
    runtime.handle('task_b', AssignRoles(make_assignment('robot_1', 'robot_2')))
    assert runtime.handle('task_b', StartTask()).reasons == ('WAITING_APPROVED_PREDECESSOR',)
    assert nav.requests == []
    runtime.store.close()


def test_local_model_order_reaches_d4_and_d2_without_direct_commands(tmp_path):
    runtime, _, _, nav = make_scenario(tmp_path)
    first, second = make_spec('task_a', 'box_a'), make_spec('task_b', 'box_b')
    for task in (first, second):
        runtime.admit(task)
    port = os.environ.get('AX_TEST_LOCAL_MODEL_PORT')
    choose = (lambda priorities: choose_local(priorities, int(port))) if port else (lambda _: 'A')
    plan = plan_for(first, second, choose)
    inputs, _, decision = evidence(runtime, plan)
    assert decision.decision == AgentDecision.ACCEPTED
    accepted, snapshot = inputs.accepted_plan(runtime.clock())
    deps = accepted_task_dependencies(accepted, snapshot, runtime.registry.states)
    assert set(plan.task_ids) == {'task_a', 'task_b'}
    assert dict(deps) == {plan.task_ids[1]: {plan.task_ids[0]}}
    assert runtime.record_accepted_task_order(deps, plan_id=plan.plan_id, plan_revision=1, snapshot_id=7) == (
        'AGENT_TASK_ORDER_RECORDED')
    assert not nav.requests
    runtime.store.close()


def test_conflicting_snapshot_at_same_timestamp_blocks_approved_order(tmp_path):
    runtime, _, _, _ = make_scenario(tmp_path)
    first, second = make_spec('task_a', 'box_a'), make_spec('task_b', 'box_b')
    runtime.admit(first)
    runtime.admit(second)
    plan = plan_for(first, second)
    now = runtime.clock()
    inputs, snapshot, _ = evidence(runtime, plan)
    assert inputs.accepted_plan(now) is not None
    conflict = deepcopy(snapshot)
    conflict.tasks[1].schedule_revision += 1
    inputs.observe('snapshot', conflict, now)
    inputs.observe('snapshot', snapshot, now)
    assert inputs.accepted_plan(now) is None
    runtime.store.close()


def test_record_only_decision_produces_no_d2_order(tmp_path):
    runtime, _, _, _ = make_scenario(tmp_path)
    first, second = make_spec('task_a', 'box_a'), make_spec('task_b', 'box_b')
    runtime.admit(first)
    runtime.admit(second)
    inputs, _, decision = evidence(runtime, plan_for(first, second), OperationMode.ADVISORY)
    assert decision.decision == AgentDecision.RECORDED_ONLY
    assert inputs.accepted_plan(runtime.clock()) is None
    assert runtime.registry.states['task_b'].start_after_tasks == ()
    runtime.store.close()
