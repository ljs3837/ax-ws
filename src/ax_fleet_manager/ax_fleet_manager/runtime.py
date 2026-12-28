"""엔진·원장·포트를 잇는 실행 결합(개발 모의 전용).

순서: 평가 → 원장 기록(상태·의도) → 반영 → 실행 ID별 goal UUID 예약 기록 → 포트 전송.
원장 기록이 실패하면 반영·전송하지 않고 이 runtime을 고장 상태로 두어 새 명령을 막는다.
예약 뒤 중단·응답 실종은 미확정으로 남고 자동 재전송하지 않는다.

관측·Tick 판정 축약: 관측 사건(ObservationReceived)과 주기 사건(Tick)의 판정이 효과 없음·내용 보기
(content_view, last_sim_time_s 제외) 동일·evidence_used 불변이면 원장에 쓰지 않고 메모리에만 반영한다
(revision 유지). live A4 정지 관측(20 Hz)·주기 Tick마다 상태 전체를 쓰면 사건 이력(작업별 500건)이
밀려나기 때문이다. 다른 사건 종류는 대상이 아니다.
관측 버퍼는 원래 복원 때 버리는 값이고, 생략한 판정의 사유는 횟수만 메모리에 세고 처음 한 번 notes에 남긴다.
"""
import math
import sqlite3
import time
from collections import Counter
from dataclasses import asdict, is_dataclass, replace
from graphlib import CycleError, TopologicalSorter

from . import group_model as gm
from .group_events import (
    AssignRoles, Decision, DispatchFailed, DispatchReserved, DispatchSent, ObservationReceived,
    RouteStaging, StartTask, StoreFault, Tick,
)
from .group_machine import EngineLimits, content_view, mark_lock_reserved, restore_state
from .ports import PortError
from .registry import GroupRegistry
from .task_store import DispatchAlreadyReserved, StoreError


# 이 프로세스의 CLOCK_BOOTTIME과 sim time을 함께 읽는 기본 시계(sim은 호출자가 주입)
def boottime_s():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


# 사건을 원장 사건 기록용 사전으로 바꾼다
def _payload(event):
    if not is_dataclass(event):
        return {}

    data = asdict(event)
    return {k: (v if isinstance(v, (str, int, float, bool, tuple, type(None))) else str(v))
            for k, v in data.items()}


# 예약·전송 기록과 복원 상태를 맞춘다: 예약됐던 실행은 미확정(재전송 없음). 상태 기록 전에 멈춰
# 예약 표에만 남은 잠금 요청도 인계 상태를 UNKNOWN으로 둔다
def reconcile_dispatch_rows(state, rows):
    for row in rows:
        run = state.steps[row['step_key']]
        if (row['status'] in ('SUBMITTING', 'RESERVED', 'SENT')
                and run.status in ('INTENDED', 'UNCERTAIN')):
            run.status = 'UNCERTAIN'
            run.goal_uuid = row['goal_uuid'] or run.goal_uuid
            run.execution_id = row['execution_id']

        if row['goal_uuid']:
            mark_lock_reserved(state, row['step_key'])


# 원장 작업의 모드·live 허용 종류가 runtime 설정과 같은지. 다르면 STORE_MODE_MISMATCH로 거부한다
def check_store_mode(states, mode, live_kinds):
    for state in states:
        if state.mode != mode or tuple(state.live_kinds) != tuple(live_kinds):
            raise gm.SpecError('STORE_MODE_MISMATCH',
                               f'{state.spec.task_id}: {state.mode}{list(state.live_kinds)} '
                               f'!= {mode}{list(live_kinds)}')


# 원장 작업의 지도 revision이 runtime 카탈로그와 같은지. 다르면 STORE_MAP_REVISION_MISMATCH로 거부한다.
# 종료 작업도 포함한다(지도 revision이 바뀌면 새 원장으로 시작한다). 원장을 버리거나 고치지 않는다
def check_store_map_revision(states, map_revision):
    for state in states:
        if state.spec.map_revision != map_revision:
            raise gm.SpecError('STORE_MAP_REVISION_MISMATCH',
                               f'{state.spec.task_id}: {state.spec.map_revision} != {map_revision}')


def pristine_intake(state, dispatch_rows):
    """A queued receipt can be offered for its first assignment in a new session."""
    return (state.task_state == gm.TASK_QUEUED and state.assignment is None
            and state.spec.input_source_id.startswith(('d2_receipt:', 'd2_register:'))
            and state.transfer_state == gm.TRANSFER_NONE and not state.transfer_id
            and not (state.inhibit or state.hold_ids or state.cancel_requested or state.failure_event_id
                     or state.physical_started or state.object_isolated or state.evidence_used or dispatch_rows)
            and state.object_state == gm.INV_AT_SOURCE
            and all(run.status == 'PENDING' and not run.execution_id and not run.goal_uuid
                    for run in state.steps.values()))


SPARE_REBIND_INHIBIT = 'SPARE_INPUTS_REQUIRE_REBINDING'
SPARE_AUTHORITY_INHIBIT = 'SPARE_AWAITING_D4_AUTHORITY'


def spare_waiting_for_inputs(state):
    return (state.assignment is not None and state.assignment.assignment_generation > 1
            and state.task_state == gm.TASK_ASSIGNED and state.inhibit == [SPARE_REBIND_INHIBIT]
            and not state.hold_ids and not state.cancel_requested and not state.physical_started
            and state.transfer_state == gm.TRANSFER_NONE and state.object_state == gm.INV_AT_SOURCE
            and all(run.status == 'PENDING' and not run.execution_id and not run.goal_uuid
                    for run in state.steps.values()))


def prestart_replacement_state(state):
    return (state.task_state == gm.TASK_ASSIGNED and state.assignment is not None
            and not (state.hold_ids or state.cancel_requested or state.physical_started
                     or state.object_isolated or state.failure_event_id)
            and state.transfer_state == gm.TRANSFER_NONE and not state.transfer_id
            and state.object_state == gm.INV_AT_SOURCE
            and all(run.status == 'PENDING' and not run.execution_id and not run.goal_uuid
                    for run in state.steps.values()))


# 원장 쓰기를 생략할 수 있는 사건 종류(관측·주기)
# Submitting one navigation goal takes about 60 ms.
ROUTE_SLICE_S = .05
SKIPPABLE_EVENTS = (ObservationReceived, Tick)


# 원장 쓰기를 생략해도 되는 판정인지: 관측·Tick 사건이고, 효과가 없고, 내용 보기와 근거 요약이 같다
def observation_only(previous, event, decision):
    if not isinstance(event, SKIPPABLE_EVENTS) or decision.effects:
        return False

    after = decision.next_state

    return (content_view(after) == content_view(previous)
            and after.evidence_used == previous.evidence_used)


class GroupRuntime:
    """작업 모음 하나의 실행 결합. ports는 {'LOCAL_TASK': 포트, 'NAVIGATION': 포트}."""

    # 원장에서 상태를 복원하고(새 명령 차단) 포트·시계를 연결한다. 원장 작업의 모드·live 허용 종류·
    # 지도 revision이 이 runtime과 다르면 아무것도 쓰지 않고 거부한다(모의 원장을 혼합 모드로,
    # 이전 지도 revision 원장을 새 카탈로그로 열지 않는다)
    def __init__(self, store, ports, clock, map_revision, locations,
                 mode=gm.MODE_DEVELOPMENT_MOCK, max_tasks=64, live_kinds=(),
                 limits=EngineLimits(), source_pick_ready=None, resume_queued_intake=False,
                 dispatch_blocker=None, unload_place_ready=None):
        self.store = store
        self.ports = ports
        self.clock = clock
        self.source_pick_ready = source_pick_ready
        self.unload_place_ready = unload_place_ready
        self.dispatch_blocker = dispatch_blocker
        self.registry = GroupRegistry(map_revision, locations, max_tasks=max_tasks, mode=mode,
                                      live_kinds=live_kinds, limits=limits)
        self.fault = None
        self.notes = []
        self.navigation_routes = {}
        self.next_route = None
        # 관측·Tick 판정 축약으로 원장 쓰기를 생략한 횟수와 그 판정 사유별 횟수((작업, 사유) → 횟수)
        self.skipped_observation_writes = 0
        self.skipped_observation_reasons = Counter()

        states = store.load_states()
        check_store_mode(states, self.registry.mode, self.registry.live_kinds)
        check_store_map_revision(states, self.registry.map_revision)

        # 복원 상태(관측 폐기·진행 중 단계 미확정·RESTORED_UNRECONCILED)를 먼저 원장에 남긴다
        for state in states:
            rows = store.dispatch_rows(state.spec.task_id)
            if resume_queued_intake and (pristine_intake(state, rows)
                                         or not rows and (spare_waiting_for_inputs(state) or
                                                          prestart_replacement_state(state)
                                                          and state.inhibit == [SPARE_AUTHORITY_INHIBIT])):
                restored = replace(state, observations={}, retired_sessions={}, last_sim_time_s=-1.,
                                   revision=state.revision + 1)
            else:
                restored = restore_state(state)
                reconcile_dispatch_rows(restored, rows)
            store.record_decision(state.spec.task_id, state.revision, Decision(restored),
                                  'Restore', {'previous_revision': state.revision})
            self.registry.commit(state.spec.task_id, restored)

    # 새 작업 수용: 검사 → 원장 기록 → 등록
    def admit(self, spec):
        if self.fault:
            raise StoreError(f'원장 고장으로 새 작업 거부: {self.fault}')

        self.registry.check_admission(spec)
        state = gm.new_group_state(spec, self.registry.mode, self.registry.live_kinds)
        self.store.create_task(state)
        self.registry.commit(spec.task_id, state)

        return state

    # 원장 고장: 메모리 상태에 차단을 남기고 이후 모든 전송을 막는다(원장에는 쓰지 못할 수 있음)
    def _enter_fault(self, task_id, reason):
        self.fault = reason
        decision = self.registry.evaluate(task_id, StoreFault(reason), self.clock())
        self.registry.commit(task_id, decision.next_state)
        self.notes.append(('STORE_FAULT', task_id, reason))

        return decision.next_state

    def _dispatch_block_reason(self, state, now):
        return self.dispatch_blocker(state, now) if self.dispatch_blocker is not None else ''

    def start_dependencies_ready(self, state):
        states = self.registry.states
        return all(task_id in states and states[task_id].task_state == gm.TASK_COMPLETED
                   for task_id in state.start_after_tasks)

    def record_accepted_task_order(self, dependencies, *, plan_id, plan_revision, snapshot_id):
        """Record added task boundaries from a current authenticated D4 decision."""
        states = self.registry.states
        if self.fault:
            return 'RUNTIME_STORE_FAULT'
        graph = {key: set(state.start_after_tasks) for key, state in states.items()}
        updates = []
        for task_id, predecessors in dependencies.items():
            previous = states.get(task_id)
            if (previous is None or previous.task_state != gm.TASK_QUEUED
                    or previous.assignment is not None or previous.inhibit or previous.cancel_requested
                    or previous.hold_ids or not predecessors <= states.keys()):
                return 'AGENT_TASK_ORDER_STATE_CHANGED'
            graph[task_id].update(predecessors)
            required = tuple(sorted(graph[task_id]))
            if required != previous.start_after_tasks:
                spec = replace(previous.spec, schedule_revision=previous.spec.schedule_revision + 1)
                updates.append((previous, replace(previous, spec=spec, revision=previous.revision + 1,
                                                  start_after_tasks=required)))
        try:
            tuple(TopologicalSorter(graph).static_order())
        except CycleError:
            return 'AGENT_TASK_ORDER_CYCLE'
        if not updates:
            return 'AGENT_TASK_ORDER_ALREADY_RECORDED'
        try:
            self.store.record_agent_schedule(updates, plan_id, plan_revision, snapshot_id)
        except StoreError as error:
            self._enter_fault(updates[0][0].spec.task_id, f'STORE_WRITE_FAILED:{error}')
            return 'STORE_WRITE_FAILED'
        for _, updated in updates:
            self.registry.commit(updated.spec.task_id, updated)
        return 'AGENT_TASK_ORDER_RECORDED'

    def inhibit_for_spare_authority(self, task_id):
        state = self.registry.states[task_id]
        now = self.clock()
        if (self.fault or not now.time_valid or now.sim_time_s < state.last_sim_time_s
                or not prestart_replacement_state(state) or state.inhibit):
            return False
        try:
            if self.store.dispatch_rows(task_id):
                return False
            updated = replace(state, inhibit=[SPARE_AUTHORITY_INHIBIT], revision=state.revision + 1)
            self.store.record_decision(task_id, state.revision, Decision(updated),
                                       'SpareOldAssignmentInhibited', {'assignment': asdict(state.assignment)})
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_SPARE_INHIBIT_FAILED:{error}')
            return False
        self.registry.commit(task_id, updated)
        return True

    def prepare_spare_assignment(self, task_id, role, candidate, departing_actuation,
                                 required_capabilities, authorization):
        """Persist a D4-authorized pre-start replacement without starting it."""
        from .reassignment import SpareAssignmentAuthority, check_spare_reassignment

        state = self.registry.states[task_id]
        now = self.clock()
        if (self.fault or not now.time_valid or now.sim_time_s < state.last_sim_time_s
                or not prestart_replacement_state(state)
                or state.inhibit not in ([], [SPARE_AUTHORITY_INHIBIT])):
            return Decision(state, (), ('REASSIGNMENT_PRESTART_REQUIRED',))
        try:
            dispatched = self.store.dispatch_rows(task_id)
        except StoreError as error:
            fault = self._enter_fault(task_id, f'STORE_READ_FAILED:{error}')
            return Decision(fault, (), ('STORE_READ_FAILED',))
        if dispatched:
            return Decision(state, (), ('REASSIGNMENT_PRIOR_DISPATCH',))
        allowed, reasons = check_spare_reassignment(state, role, candidate, departing_actuation,
                                                     required_capabilities, now, self.registry.states.values())
        if not allowed:
            return Decision(state, (), reasons)
        previous = state.assignment
        departing = previous.robot_for(role)
        replacement_robot = candidate['robot_id']
        if (not isinstance(authorization, SpareAssignmentAuthority) or authorization.task_id != task_id
                or authorization.task_revision != state.spec.task_revision
                or authorization.previous_assignment != previous
                or authorization.departing_robot != departing or authorization.replacement_robot != replacement_robot
                or not authorization.revocation_id or not authorization.replay_barrier_id
                or not math.isfinite(authorization.expires_boottime_s)
                or not 0 < authorization.expires_boottime_s - now.boottime_s):
            return Decision(state, (), ('D4_REASSIGNMENT_AUTHORIZATION_REQUIRED',))
        replacement = gm.Assignment(
            authorization.next_assignment_id, previous.assignment_generation + 1,
            replacement_robot if role == gm.MANIPULATOR else previous.manipulator_robot_id,
            replacement_robot if role == gm.TRANSPORTER else previous.transporter_robot_id,
        )
        if replacement.assignment_id == previous.assignment_id:
            return Decision(state, (), ('D4_REASSIGNMENT_ASSIGNMENT_ID_REUSED',))
        root = authorization.next_root_execution_id
        if (not isinstance(root, str) or not gm.ID_PATTERN.fullmatch(root)
                or any(other.spec.root_execution_id == root for other in self.registry.states.values())):
            return Decision(state, (), ('D4_REASSIGNMENT_EXECUTION_ROOT_REQUIRED',))
        try:
            gm.validate_assignment(replacement)
        except gm.SpecError as error:
            return Decision(state, (), (error.code,))
        conflict = self.registry.assignment_conflict(task_id, replacement)
        if conflict:
            return Decision(state, (), (conflict,))
        updated = replace(state, assignment=replacement, revision=state.revision + 1,
                          spec=replace(state.spec, task_revision=state.spec.task_revision + 1, root_execution_id=root),
                          observations={}, retired_sessions={}, inhibit=[SPARE_REBIND_INHIBIT])
        decision = Decision(updated, (), ('REASSIGNMENT_RECORDED',))
        try:
            self.store.record_decision(task_id, state.revision, decision, 'SpareAssignmentPrepared', {
                'previous_assignment': asdict(previous), 'assignment': asdict(replacement),
                'previous_execution_root': state.spec.root_execution_id, 'execution_root': root,
                'revocation_id': authorization.revocation_id, 'replay_barrier_id': authorization.replay_barrier_id,
            })
        except StoreError as error:
            fault = self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return Decision(fault, (), ('STORE_WRITE_FAILED',))
        self.registry.commit(task_id, updated)
        return decision

    def finish_spare_rebind(self, task_id, expected_revision):
        """Release the input-rebinding hold after the live port has matched its new inputs."""
        state = self.registry.states[task_id]
        now = self.clock()
        if (self.fault or state.revision != expected_revision or not spare_waiting_for_inputs(state)
                or not now.time_valid or now.sim_time_s < state.last_sim_time_s
                or self._dispatch_block_reason(state, now)):
            return False
        try:
            if self.store.dispatch_rows(task_id):
                return False
            updated = replace(state, inhibit=[], revision=state.revision + 1)
            self.store.record_decision(task_id, state.revision, Decision(updated), 'SpareInputsRebound',
                                       {'assignment_id': state.assignment.assignment_id,
                                        'root_execution_id': state.spec.root_execution_id})
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_REBIND_FAILED:{error}')
            return False
        self.registry.commit(task_id, updated)
        return True

    # 사건 하나 처리. 원장 기록이 끝난 판정만 반영·전송한다
    def handle(self, task_id, event):
        if self.fault:
            state = self.registry.states[task_id]
            return Decision(state, (), ('RUNTIME_STORE_FAULT',))

        now = self.clock()
        previous = self.registry.states[task_id]
        if isinstance(event, (StartTask, AssignRoles)) and any(reason in previous.inhibit for reason in (
                SPARE_AUTHORITY_INHIBIT, SPARE_REBIND_INHIBIT)):
            return Decision(previous, (), ('SPARE_REPLACEMENT_PENDING',))
        if isinstance(event, StartTask) and not self.start_dependencies_ready(previous):
            return Decision(previous, (), ('WAITING_APPROVED_PREDECESSOR',))
        ready = self.source_pick_ready is None or self.source_pick_ready(previous)
        unload_ready = self.unload_place_ready is None or self.unload_place_ready(previous)
        decision = self.registry.evaluate(task_id, event, now, source_pick_ready=ready,
                                          unload_place_ready=unload_ready,
                                          dispatch_blocker=self._dispatch_block_reason(previous, now))

        if observation_only(previous, event, decision):
            return self._commit_without_store(task_id, previous, decision)

        try:
            self.store.record_decision(task_id, previous.revision, decision,
                                       type(event).__name__, _payload(event))
        except StoreError as error:
            state = self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return Decision(state, (), decision.reasons + ('STORE_WRITE_FAILED',))

        self.registry.commit(task_id, decision.next_state)

        for intent in decision.effects:
            self._execute(task_id, intent)

        return decision

    # 원장에 쓰지 않는 관측·Tick 판정: 메모리에만 반영하고 revision은 원장 값(직전 값)을 유지한다.
    # 다음에 원장에 쓰는 판정의 expected_revision이 원장과 맞아야 하기 때문이다
    def _commit_without_store(self, task_id, previous, decision):
        state = replace(decision.next_state, revision=previous.revision)
        self.registry.commit(task_id, state)
        self.skipped_observation_writes += 1

        for reason in decision.reasons:
            key = (task_id, reason)
            if not self.skipped_observation_reasons[key]:
                self.notes.append(('OBSERVATION_REASON_NOT_STORED', task_id, reason))
            self.skipped_observation_reasons[key] += 1

        return Decision(state, (), decision.reasons)

    # 의도 하나 실행: 예약 기록 → 전송. 미지원 포트·고장이면 보내지 않는다
    def _execute(self, task_id, intent):
        if self.fault:
            return

        port = self.ports.get('LOCAL_TASK' if intent.kind == 'CANCEL' else intent.kind)
        mode = self.registry.mode
        live_kinds = self.registry.live_kinds

        if intent.kind == 'CANCEL':
            if intent.operation == 'NAVIGATE_TO':
                route = self.navigation_routes.get(intent.execution['execution_id'])
                if route:
                    route[3].abort('D3_ROUTE_CANCELED')
                    return
                port = self.ports.get('NAVIGATION')
            try:
                if port is None or not port.supported(mode, live_kinds):
                    raise PortError('PORT_UNSUPPORTED', uncertain=False)
                port.cancel(intent)
            except PortError as error:
                self.notes.append(('CANCEL_NOT_SENT', intent.step_key, error.reason))
            return

        execution_id = intent.execution['execution_id']
        if port is None or not port.supported(mode, live_kinds):
            self.handle(task_id, DispatchFailed(execution_id, False, 'PORT_UNSUPPORTED'))
            return

        # 같은 판정의 앞선 의도가 실패·미확정이 되었으면 남은 의도도 보내지 않는다
        state = self.registry.states[task_id]
        run = state.steps[intent.step_key]
        blocked = self._dispatch_block_reason(state, self.clock())
        if state.inhibit or state.hold_ids or state.cancel_requested or blocked or run.status != 'INTENDED':
            if run.status == 'INTENDED':
                self.handle(task_id, DispatchFailed(execution_id, False, blocked or 'BLOCKED_BEFORE_SEND'))
            return

        # 주행은 D1이 goal UUID를 만든다(execution_id 결합). 로컬 작업은 D2가 먼저 예약한다
        if getattr(port, 'generates_goal_uuid', False):
            self._submit_navigation(task_id, intent, port)
            return

        try:
            goal_uuid = self.store.reserve_dispatch(execution_id)
        except DispatchAlreadyReserved as error:
            self.notes.append(('ALREADY_RESERVED_NOT_RESENT', execution_id, str(error)))
            return
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchReserved(execution_id, goal_uuid))
        if self.fault:
            return

        try:
            port.dispatch(intent, goal_uuid)
        except PortError as error:
            status = 'UNCERTAIN' if error.uncertain else 'NOT_SENT'
            try:
                self.store.update_dispatch(execution_id, status)
            except StoreError as store_error:
                self._enter_fault(task_id, f'STORE_WRITE_FAILED:{store_error}')
                return
            self.handle(task_id, DispatchFailed(execution_id, error.uncertain, error.reason))
            return

        try:
            self.store.update_dispatch(execution_id, 'SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchSent(execution_id))

    # 주행 전송: SUBMITTING 기록 → D1 submit(같은 execution_id) → D1 goal UUID 기록 → 상태 반영.
    # D2는 주행 UUID를 만들지 않는다. UUID 기록 전에 멈추면 재시작에서 재전송 없이 미확정으로 남는다
    def _submit_navigation(self, task_id, intent, port):
        execution_id = intent.execution['execution_id']

        if any(pending.robot_id == intent.robot_id for _, pending, _, _ in self.navigation_routes.values()):
            self.handle(task_id, DispatchFailed(execution_id, False, 'D3_ROBOT_ROUTE_BUSY'))
            return

        try:
            self.store.begin_submit(execution_id)
        except DispatchAlreadyReserved as error:
            self.notes.append(('ALREADY_SUBMITTED_NOT_RESENT', execution_id, str(error)))
            return
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        prepare = getattr(port, 'prepare_route', None)
        try:
            route = prepare(intent) if prepare else None
        except PortError as error:
            self._navigation_failed(task_id, execution_id, error.uncertain, error.reason)
            return
        if route is not None:
            self.handle(task_id, RouteStaging(execution_id))
            if not self.fault:
                self.navigation_routes[execution_id] = (task_id, intent, port, route)
            else:
                route.close()
            return
        self._send_final_navigation(task_id, intent, port)

    def poll_navigation_routes(self):
        """Complete staged passages before committing the final D1 goal UUID.

        Sending goals for four robots in one call kept the lidar callbacks waiting for 0.5 s, so D1 stopped the
        robots for stale scans (w45, w52, w53). The routes left when the slice ends come first in the next call.
        """
        started = time.monotonic()
        routes = list(self.navigation_routes.items())
        first = next((i for i, (key, _) in enumerate(routes) if key == self.next_route), 0)
        self.next_route = None
        for execution_id, (task_id, intent, port, route) in routes[first:] + routes[:first]:
            state = self.registry.states[task_id]
            run = state.steps[intent.step_key]
            assignment = state.assignment
            blocked = self._dispatch_block_reason(state, self.clock())
            allowed = not (self.fault or state.inhibit or state.cancel_requested or state.hold_ids or blocked)
            allowed = (allowed and run.status == 'STAGING' and assignment is not None
                       and assignment.assignment_id == intent.execution['assignment_id']
                       and assignment.assignment_generation == intent.execution['assignment_generation'])
            if allowed and time.monotonic() - started >= ROUTE_SLICE_S:
                # A route that lost its permission is still aborted in this call.
                self.next_route = self.next_route or execution_id
                continue
            try:
                if not allowed:
                    route.abort(blocked or 'D3_ROUTE_NO_LONGER_AUTHORIZED')
                phase = route.advance()
            except (RuntimeError, ValueError, sqlite3.Error) as error:
                del self.navigation_routes[execution_id]
                reason = f'D3_ROUTE_STATE_UNAVAILABLE:{type(error).__name__}'
                try:
                    route.inhibit_owned_goals(reason)
                except (RuntimeError, ValueError, sqlite3.Error) as hold_error:
                    self.notes.append(('ROUTE_INHIBIT_FAILED', task_id, type(hold_error).__name__))
                route.close()
                if not self.fault:
                    self._navigation_failed(task_id, execution_id, True, reason)
                continue
            if phase not in ('ready', 'failed'):
                continue
            del self.navigation_routes[execution_id]
            route.close()
            if phase == 'ready' and allowed:
                self._send_final_navigation(task_id, intent, port, getattr(route, 'corridor_wait_s', None))
            elif not self.fault:
                self._navigation_failed(task_id, execution_id, True, route.failure or 'D3_ROUTE_FAILED')

    def _navigation_failed(self, task_id, execution_id, uncertain, reason):
        try:
            self.store.update_dispatch(execution_id, 'UNCERTAIN' if uncertain else 'NOT_SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return
        self.handle(task_id, DispatchFailed(execution_id, uncertain, reason))

    def _send_final_navigation(self, task_id, intent, port, corridor_wait_s=None):
        execution_id = intent.execution['execution_id']
        try:
            goal_uuid = port.dispatch(intent, None)
        except PortError as error:
            self._navigation_failed(task_id, execution_id, error.uncertain, error.reason)
            return

        # D1이 UUID를 돌려주지 않으면 보냈는지 알 수 없다(미확정)
        try:
            self.store.record_submitted(execution_id, goal_uuid)
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchReserved(execution_id, goal_uuid, corridor_wait_s))
        if self.fault:
            return

        try:
            self.store.update_dispatch(execution_id, 'SENT')
        except StoreError as error:
            self._enter_fault(task_id, f'STORE_WRITE_FAILED:{error}')
            return

        self.handle(task_id, DispatchSent(execution_id))

    # 현재 작업 상태 목록
    def states(self):
        return list(self.registry.states.values())
