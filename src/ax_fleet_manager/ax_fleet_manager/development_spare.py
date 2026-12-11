"""Exchange an authenticated pre-start replacement with the Gazebo D4 process."""

from dataclasses import asdict
import json

from ax_interfaces.msg import ActuationState, CorridorState, LoadState, LocalizationHealth, SafetyState
from std_msgs.msg import String

from . import group_model as gm
from .live_adapters import actuation_fields, actuation_rejection
from .reassignment import (
    ACTUATION_EXPIRY_S, DEVELOPMENT_SPARE_ROOT, SPARE_CAPABILITY, SpareAssignmentAuthority,
    check_spare_reassignment, summary_fields,
)
from .runtime import SPARE_AUTHORITY_INHIBIT, prestart_replacement_state


class DevelopmentSpare:
    def __init__(self, node):
        self.node = node
        self.actuation = {}
        self.pending = {}
        self.publisher = node.create_publisher(String, DEVELOPMENT_SPARE_ROOT + '/request', 10)
        node.create_subscription(String, DEVELOPMENT_SPARE_ROOT + '/decision', self.accept, 10)

    def observe_actuation(self, robot, message, received):
        fields = actuation_fields(message)
        if not actuation_rejection(fields, robot):
            self.actuation[robot] = fields, received
        else:
            self.actuation.pop(robot, None)

    def eligible(self, state, role, now, snapshot):
        spec, assignment = state.spec, state.assignment
        failing = assignment.robot_for(role)
        fields, received = self.actuation.get(failing, (None, 0.))
        if not 0 <= now.boottime_s - received <= ACTUATION_EXPIRY_S:
            return
        tasks = [row for row in snapshot.tasks if row.task_id == spec.task_id and row.team_id == spec.team_id]
        if (len(tasks) != 1 or tasks[0].task_revision != spec.task_revision
                or tasks[0].assignment_generation != assignment.assignment_generation
                or tasks[0].state != gm.TASK_ASSIGNED or tasks[0].hold_ids
                or (tasks[0].manipulator_robot_id, tasks[0].transporter_robot_id) != assignment.robots()):
            return
        if (snapshot.inventory.map_revision != spec.map_revision or not snapshot.corridors
                or any(row.state == CorridorState.BLOCKED_UNKNOWN or row.owner_robot_id == failing
                       for row in snapshot.corridors)):
            return
        candidates = []
        required = (SPARE_CAPABILITY[role],)
        for robot in snapshot.robots:
            target = robot.robot_id
            if (target in assignment.robots() or target not in self.node.d1_clients
                    or role == gm.MANIPULATOR and (target not in self.node.arm_proofs
                        or self.node.require_intake_surface and target not in self.node.intake_surface_robots)
                    or robot.actuation_state != ActuationState.STOPPED
                    or robot.localization_state != LocalizationHealth.OK
                    or robot.safety_level not in (SafetyState.CLEAR, SafetyState.SLOWDOWN_REQUIRED)
                    or role == gm.TRANSPORTER and (not robot.load_applicable or robot.load_state != LoadState.EMPTY)
                    or any(row.owner_robot_id == target for row in snapshot.corridors)):
                continue
            candidate = summary_fields(robot)
            allowed, _ = check_spare_reassignment(state, role, candidate, fields, required, now,
                                                   self.node.runtime.registry.states.values())
            if allowed:
                candidates.append(candidate)
        if len(candidates) == 1:
            return candidates[0], fields, required

    def tick(self, now):
        runtime = self.node.runtime
        snapshot = self.node.fleet_input.current(now)
        if runtime.fault or snapshot is None:
            return
        self.pending = {task_id: row for task_id, row in self.pending.items()
                        if 0 <= now.boottime_s - row[1] < 2.}
        for task_id, state in list(runtime.registry.states.items()):
            if state.inhibit == [SPARE_AUTHORITY_INHIBIT]:
                self.node.intake_waiting[task_id] = SPARE_AUTHORITY_INHIBIT
            if (not prestart_replacement_state(state) or state.inhibit not in ([], [SPARE_AUTHORITY_INHIBIT])
                    or not state.spec.input_source_id.startswith(('d2_register:', 'd2_receipt:'))
                    or self.node._d4_hold_reason(state, now)):
                continue
            existing = self.pending.get(task_id)
            if existing is not None:
                continue
            failed = [role for role in gm.ROLES if any(
                row.robot_id == state.assignment.robot_for(role) and row.safety_meta.valid
                and row.safety_level >= SafetyState.STOP_REQUIRED and row.actuation_state == ActuationState.STOPPED
                for row in snapshot.robots)]
            if len(failed) != 1:
                continue
            role = failed[0]
            match = self.eligible(state, role, now, snapshot)
            if match is None or (not state.inhibit and not runtime.inhibit_for_spare_authority(task_id)):
                continue
            current = runtime.registry.states[task_id]
            request = {'version': 1, 'task_id': task_id, 'task_revision': current.spec.task_revision,
                       'ledger_revision': current.revision, 'role': role, 'previous': asdict(current.assignment),
                       'replacement': match[0]['robot_id'], 'd4_session': snapshot.meta.source_session_id}
            self.pending[task_id] = request, now.boottime_s
            self.node.intake_waiting[task_id] = SPARE_AUTHORITY_INHIBIT
            self.publisher.publish(String(data=json.dumps(request)))

    def accept(self, message):
        if len(message.data) > 4096:
            return
        try:
            response = json.loads(message.data)
            request = response['request']
            task_id = request['task_id']
            previous, received = self.pending[task_id]
        except (ValueError, TypeError, KeyError):
            return
        now = self.node._engine_clock()
        if previous != request or not 0 <= now.boottime_s - received < 2.:
            return
        runtime = self.node.runtime
        state = runtime.registry.states.get(task_id)
        snapshot = self.node.fleet_input.current(now)
        if (state is None or snapshot is None or state.revision != request['ledger_revision']
                or not prestart_replacement_state(state) or state.inhibit != [SPARE_AUTHORITY_INHIBIT]
                or snapshot.meta.source_session_id != request['d4_session']
                or self.node._d4_hold_reason(state, now)):
            return
        role = request['role']
        match = self.eligible(state, role, now, snapshot)
        if match is None or match[0]['robot_id'] != request['replacement']:
            return
        try:
            ids = [response[key] for key in ('assignment_id', 'execution_root', 'revocation_id', 'replay_barrier_id')]
            if any(not isinstance(value, str) or not gm.ID_PATTERN.fullmatch(value) for value in ids):
                return
        except (KeyError, TypeError):
            return
        candidate, actuation, required = match
        authority = SpareAssignmentAuthority(task_id, state.spec.task_revision, state.assignment,
                                             state.assignment.robot_for(role), request['replacement'],
                                             *ids, received + 2.)
        runtime.prepare_spare_assignment(task_id, role, candidate, actuation, required, authority)
