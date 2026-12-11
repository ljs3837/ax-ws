"""Describe D2 spare reassignment evidence for a Gazebo task without changing its assignment."""

import argparse
from collections import Counter
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import time

from gazebo_session_environment import use_session


def load_states(database):
    from ax_fleet_manager.task_store import state_from_dict

    uri = database.resolve(strict=True).as_uri() + '?mode=ro'
    with closing(sqlite3.connect(uri, uri=True, timeout=.5)) as connection:
        return [state_from_dict(json.loads(raw)) for (raw,) in connection.execute('SELECT state_json FROM tasks')]


def stamp(meta):
    time_msg = meta.header.stamp
    return time_msg.sec + time_msg.nanosec / 1e9


def meta_fields(meta):
    return {'source_id': meta.source_id, 'source_session_id': meta.source_session_id,
            'revision': meta.revision, 'stamp_s': stamp(meta), 'valid': meta.valid}


def summary_fields(robot):
    data = {key: getattr(robot, key) for key in ('robot_id', 'role', 'availability', 'assignment_id',
                                                'assignment_generation', 'load_applicable')}
    data['capabilities'] = list(robot.capabilities)
    for key in ('actuation', 'safety', 'localization', 'load'):
        data[key + '_meta'] = meta_fields(getattr(robot, key + '_meta'))
    return data


def compare_next_leg(state, role, robot, predictor):
    from ax_fleet_manager.task_store import eta_sample

    step = next((item for item in state.spec.steps if item.robot_role == role
                 and item.operation == 'NAVIGATE_TO' and state.steps[item.step_key].status == 'PENDING'), None)
    if step is None:
        return None
    row = eta_sample(state, step, state.steps[step.step_key])
    row.update(robot_id=robot.robot_id, from_location_id=robot.location_id or None)
    result = predictor.predict(row)
    return {'step': step.step_key, 'from_location_hint': row['from_location_id'],
            'to_location': row['to_location_id'], 'eta_sim_s': result.eta_s,
            'source': result.source, 'reasons': result.reasons}


def describe(state, states, snapshot, actuation, role, capabilities, now, predictor=None):
    from ax_fleet_manager.reassignment import check_spare_reassignment
    from ax_interfaces.msg import ActuationState, CorridorState, LoadState, LocalizationHealth, SafetyState

    task = state.spec
    assignment = state.assignment
    departing = assignment.robot_for(role)
    blockers = []
    observed = [row for row in snapshot.tasks if row.task_id == task.task_id and row.team_id == task.team_id]
    if (len(observed) != 1 or observed[0].task_revision != task.task_revision
            or observed[0].state != state.task_state
            or observed[0].transfer_state != state.transfer_state
            or observed[0].assignment_generation != assignment.assignment_generation
            or (observed[0].manipulator_robot_id, observed[0].transporter_robot_id) != assignment.robots()):
        blockers.append('TASK_SNAPSHOT_MISMATCH')
    if snapshot.inventory.map_revision != task.map_revision or not snapshot.inventory.meta.valid:
        blockers.append('MAP_OR_INVENTORY_UNCONFIRMED')
    if snapshot.missing_sources:
        blockers.append('FLEET_SOURCES_INCOMPLETE')
    if not snapshot.corridors or any(row.state == CorridorState.BLOCKED_UNKNOWN for row in snapshot.corridors):
        blockers.append('CORRIDOR_OCCUPANCY_UNKNOWN')
    if any(row.owner_robot_id == departing for row in snapshot.corridors):
        blockers.append('DEPARTING_CORRIDOR_NOT_RELEASED')
    robots = [robot for robot in snapshot.robots if robot.robot_id not in assignment.robots() and robot.role == role]
    duplicates = {robot_id for robot_id, count in Counter(row.robot_id for row in robots).items() if count > 1}
    candidates = []
    for robot in sorted(robots, key=lambda item: item.robot_id):
        if robot.robot_id in duplicates:
            continue
        _, reasons = check_spare_reassignment(state, role, summary_fields(robot), actuation,
                                               capabilities, now, states)
        reasons = list(reasons)
        if robot.actuation_state != ActuationState.STOPPED:
            reasons.append('CANDIDATE_NOT_STOPPED')
        if robot.localization_state != LocalizationHealth.OK:
            reasons.append('CANDIDATE_LOCALIZATION_UNCONFIRMED')
        if robot.safety_level not in (SafetyState.CLEAR, SafetyState.SLOWDOWN_REQUIRED):
            reasons.append('CANDIDATE_SAFETY_UNCONFIRMED')
        if role == 'TRANSPORTER' and (not robot.load_applicable or robot.load_state != LoadState.EMPTY):
            reasons.append('CANDIDATE_LOAD_NOT_CONFIRMED_EMPTY')
        if any(row.owner_robot_id == robot.robot_id for row in snapshot.corridors):
            reasons.append('CANDIDATE_CORRIDOR_NOT_RELEASED')
        candidate = {'robot_id': robot.robot_id, 'eligibility_evidence_complete': not (blockers or reasons),
                     'reasons': reasons}
        if candidate['eligibility_evidence_complete']:
            candidate['requested_replacement'] = {
                'task_revision': task.task_revision,
                'previous_assignment_id': assignment.assignment_id,
                'previous_assignment_generation': assignment.assignment_generation,
                'next_assignment_generation': assignment.assignment_generation + 1,
                'departure_actuation': actuation.get('meta'),
            }
        if predictor is not None and candidate['eligibility_evidence_complete'] and not duplicates:
            candidate['next_leg_eta'] = compare_next_leg(state, role, robot, predictor)
        candidates.append(candidate)
    if duplicates:
        blockers.append('AMBIGUOUS_FLEET_ROBOT_IDS')
        for row in candidates:
            row['eligibility_evidence_complete'] = False
    return {'scope': 'gazebo_spare_review', 'task_id': task.task_id, 'role': role, 'departing': departing,
            'assignment_id': assignment.assignment_id, 'assignment_generation': assignment.assignment_generation,
            'snapshot_id': snapshot.snapshot_id, 'required_capabilities': capabilities,
            'blockers': blockers, 'candidates': candidates, 'authorization': 'REVIEW_ONLY'}


def capture(args, departing):
    from ax_fleet_manager import group_model as gm
    from ax_fleet_manager.live_adapters import actuation_fields, actuation_rejection
    from ax_interfaces.msg import ActuationState, FleetSnapshot
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile

    received = {}

    def record(key, message):
        received[key] = message, time.clock_gettime(time.CLOCK_BOOTTIME)

    rclpy.init(args=[])
    node = Node('d2_spare_review', start_parameter_services=False,
                parameter_overrides=[Parameter('use_sim_time', value=True)])
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(FleetSnapshot, '/ax/dev/team_sim/agent/snapshot',
                             lambda msg: record('snapshot', msg), qos)
    node.create_subscription(ActuationState, f'/ax/{departing}/safety/actuation_state',
                             lambda msg: record('actuation', msg), qos)
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = gm.ClockSnapshot(time.clock_gettime(time.CLOCK_BOOTTIME),
                                   node.get_clock().now().nanoseconds / 1e9, True)
            value = received.get('snapshot')
            if value is None:
                continue
            snapshot, wall = value
            if (snapshot.meta.schema_version != 1 or snapshot.meta.source_id != 'd4_team_advisory'
                    or not snapshot.meta.source_session_id or not snapshot.meta.revision or not snapshot.meta.valid
                    or not snapshot.snapshot_id or not 0 < stamp(snapshot.meta) <= now.sim_time_s
                    or not 0 <= now.sim_time_s - stamp(snapshot.meta) < 3.
                    or not 0 <= now.boottime_s - wall < 3.):
                continue
            value = received.get('actuation')
            if value is None:
                continue
            msg, wall = value
            fields = actuation_fields(msg)
            if (msg.meta.source_id != 'a4_safety_gate' or actuation_rejection(fields, departing)
                    or not 0 <= now.boottime_s - wall <= .3):
                continue
            return snapshot, fields, now
        raise RuntimeError('No fresh, matching D4 snapshot and A4 stop evidence were received')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('task_id')
    parser.add_argument('role', choices=('MANIPULATOR', 'TRANSPORTER'))
    parser.add_argument('--capability', action='append', required=True)
    parser.add_argument('--eta-model-dir', type=Path)
    parser.add_argument('--eta-catalog', type=Path)
    parser.add_argument('--timeout', type=float, default=15.)
    args = parser.parse_args()
    if bool(args.eta_model_dir) != bool(args.eta_catalog):
        parser.error('Optional ETA comparison requires both its model and location catalog')
    predictor = None
    if args.eta_model_dir is not None:
        from ax_travel_time_ml.features import LocationCatalog
        from ax_travel_time_ml.predict import EtaPredictor
        predictor = EtaPredictor(args.eta_model_dir, catalog=LocationCatalog.load(args.eta_catalog))
    manifest = use_session(args.session)
    state_args = [item.split(':=', 1)[1] for item in manifest['command'] if item.startswith('state_dir:=')]
    if len(state_args) != 1 or not 0 < args.timeout <= 60:
        parser.error('A team session with its saved D2 ledger and a timeout in (0, 60] is required')
    database = Path(state_args[0]) / 'd2.sqlite'
    states = load_states(database)
    selected = next((state for state in states if state.spec.task_id == args.task_id), None)
    if selected is None or selected.assignment is None:
        parser.error('The requested task must already have a D2 assignment')
    snapshot, actuation, now = capture(args, selected.assignment.robot_for(args.role))
    states = load_states(database)
    state = next((state for state in states if state.spec.task_id == args.task_id), None)
    if state is None or state.assignment != selected.assignment:
        parser.error('The D2 assignment changed during observation')
    print(json.dumps(describe(state, states, snapshot, actuation, args.role, args.capability, now, predictor),
                     indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
