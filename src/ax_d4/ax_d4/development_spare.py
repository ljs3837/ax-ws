"""격리 Gazebo 팀에서 명령 없는 예비 로봇 교체를 권한 부여한다.

정지·안전·재고·통로·원장 조건을 모두 확인하고 교체 execution root만
발행한다. 실제 구동 명령을 직접 만들거나 안전 정지를 해제하지 않는다.
"""

from contextlib import closing
import json
import sqlite3
import time
from uuid import uuid4

from ax_interfaces.msg import ActuationState, CorridorState, GroupTaskStatus, InventoryEntry
from ax_interfaces.msg import LoadState, LocalizationHealth, SafetyState
from std_msgs.msg import String

from .common_contract import make_execution_id


ROOT = '/ax/dev/team_sim/spare'
ASSIGNMENT_ROLE = {'MANIPULATOR': 'manipulator_robot_id', 'TRANSPORTER': 'transporter_robot_id'}
CAPABILITY = {'MANIPULATOR': 'SUCTION_PICK', 'TRANSPORTER': 'CARRY'}


class DevelopmentSpareAuthority:
    """D4 개발용 예비 교체 요청을 원장과 현재 snapshot으로 제한한다."""

    def __init__(self, node):
        self.node = node
        self.db = node.db
        with self.db:
            self.db.execute('''CREATE TABLE IF NOT EXISTS spare_authorizations (
                task_id TEXT NOT NULL, task_revision INTEGER NOT NULL,
                request TEXT NOT NULL, decision TEXT NOT NULL, PRIMARY KEY(task_id, task_revision))''')
        self.publisher = node.create_publisher(String, ROOT + '/decision', 10)
        node.create_subscription(String, ROOT + '/request', self.authorize, 10)

    def authorize(self, message):
        """요청 형식·중복·안전 조건을 검증한 뒤 허용된 결과만 발행한다."""
        if len(message.data) > 4096:
            return
        fields = {'version', 'task_id', 'task_revision', 'ledger_revision', 'role', 'previous', 'replacement',
                  'd4_session'}
        try:
            request = json.loads(message.data)
            if (not isinstance(request, dict) or request.keys() != fields or type(request['version']) is not int
                    or request['version'] != 1 or request['d4_session'] != self.node.session
                    or any(type(request[key]) is not int or request[key] < 1
                           for key in ('task_revision', 'ledger_revision'))
                    or any(type(request[key]) is not str or not 1 <= len(request[key]) <= 128
                           for key in ('task_id', 'role', 'replacement')) or request['role'] not in ASSIGNMENT_ROLE
                    or not isinstance(request['previous'], dict)):
                return
            old_root = self.admissible_root(request)
            if not old_root:
                return
            body = json.dumps(request, sort_keys=True)
            task = request['task_id'], request['task_revision']
            before = self.db.execute('SELECT request, decision FROM spare_authorizations '
                                     'WHERE task_id=? AND task_revision=?', task).fetchone()
            if before is None:
                decision = json.dumps({'request': request, 'assignment_id': 'asg-' + uuid4().hex,
                                       'execution_root': 'exec-' + uuid4().hex,
                                       'revocation_id': 'rev-' + uuid4().hex,
                                       'replay_barrier_id': 'bar-' + uuid4().hex})
                with self.db:
                    self.db.execute('INSERT INTO spare_authorizations VALUES (?, ?, ?, ?)', (*task, body, decision))
            else:
                previous_request = json.loads(before[0])
                scope = fields - {'d4_session', 'ledger_revision'}
                if any(previous_request[key] != request[key] for key in scope):
                    return
                decision = json.dumps({**json.loads(before[1]), 'request': request})
            new_root = json.loads(decision)['execution_root']
            replacements = {make_execution_id(old_root, step, operation, 0):
                            make_execution_id(new_root, step, operation, 0)
                            for step in ('load_pick_and_stow', 'unload_place') for operation in ('PICK', 'PLACE')}
            if not self.node.policy.rebind_unused_grants(task[0], replacements):
                return
        except (ValueError, TypeError, KeyError, sqlite3.Error):
            return
        self.publisher.publish(String(data=decision))

    def admissible_root(self, request):
        """교체 전 작업·정지·재고·통로·예비 로봇 조건을 모두 확인한다."""
        node = self.node
        if node.current is None or time.monotonic() - node.current_at >= 1.5:
            return False
        task_id, role = request['task_id'], request['role']
        with closing(sqlite3.connect(node.task_db, uri=True, timeout=.1)) as db:
            db.execute('BEGIN')
            row = db.execute('SELECT state_json FROM tasks WHERE task_id=?', (task_id,)).fetchone()
            if row is None or db.execute('SELECT 1 FROM dispatches WHERE task_id=? LIMIT 1', (task_id,)).fetchone():
                return False
        state = json.loads(row[0])
        spec, previous = state['spec'], state['assignment']
        if (state['mode'] != 'DEVELOPMENT_MIXED' or spec['team_id'] != node.team_id
                or spec['task_revision'] != request['task_revision'] or state['revision'] != request['ledger_revision']
                or state['task_state'] != GroupTaskStatus.ASSIGNED or previous != request['previous']
                or state['inhibit'] != ['SPARE_AWAITING_D4_AUTHORITY'] or state['hold_ids']
                or state['cancel_requested'] or state['object_isolated'] or state['physical_started']
                or state['object_state'] != InventoryEntry.AT_SOURCE or state['transfer_id']
                or state['transfer_state'] != GroupTaskStatus.TRANSFER_NONE
                or any(run['status'] != 'PENDING' or run['execution_id'] or run['goal_uuid']
                       for run in state['steps'].values())):
            return False
        departing = previous[ASSIGNMENT_ROLE[role]]
        replacement = request['replacement']
        now_ns = node.get_clock().now().nanoseconds
        tasks = node.latest('tasks', now_ns)
        inventory = node.latest('inventory', now_ns)
        corridors = node.latest('corridors', now_ns)
        if tasks is None or inventory is None or corridors is None or inventory.map_revision != spec['map_revision']:
            return False
        active = [row for row in tasks.tasks if row.task_id == task_id and row.team_id == node.team_id]
        items = [row for row in inventory.items if row.object_id == spec['object_id']]
        if (len(active) != 1 or active[0].state != GroupTaskStatus.ASSIGNED or active[0].hold_ids
                or active[0].task_revision != spec['task_revision']
                or active[0].assignment_generation != previous['assignment_generation']
                or any(getattr(active[0], field) != previous[field] for field in ASSIGNMENT_ROLE.values())
                or len(items) != 1 or items[0].state != InventoryEntry.AT_SOURCE or items[0].isolated
                or items[0].carrier_robot_id or items[0].location_id != spec['source_location_id']
                or not corridors.corridors or any(row.state == CorridorState.BLOCKED_UNKNOWN
                    or row.owner_robot_id in (departing, replacement) for row in corridors.corridors)):
            return False
        stop = node.latest((departing, 'actuation'), now_ns, .3, 2)
        fault = node.latest((departing, 'safety'), now_ns, .5)
        if (stop is None or stop.robot_id != departing or stop.meta.source_id != 'a4_safety_gate'
                or stop.state != ActuationState.STOPPED or stop.drive_allowed or stop.arm_allowed
                or fault is None or fault.robot_id != departing or fault.level < SafetyState.STOP_REQUIRED):
            return False
        records = [row for row in node.current.robots if row.robot_id == replacement]
        if (len(records) != 1 or replacement in (previous[field] for field in ASSIGNMENT_ROLE.values())
                or records[0].role != role or records[0].availability not in ('AVAILABLE', 'STANDBY_SPARE')
                or records[0].assignment_id or CAPABILITY[role] not in records[0].capabilities):
            return False
        if any(row.state in (GroupTaskStatus.ASSIGNED, GroupTaskStatus.RUNNING)
               and replacement in (row.manipulator_robot_id, row.transporter_robot_id) for row in tasks.tasks):
            return False
        stopped = node.latest((replacement, 'actuation'), now_ns, .3, 2)
        safety = node.latest((replacement, 'safety'), now_ns, .5)
        location = node.latest((replacement, 'localization'), now_ns, 1.)
        if (any(row is None or row.robot_id != replacement for row in (stopped, safety, location))
                or stopped.state != ActuationState.STOPPED or stopped.meta.source_id != 'a4_safety_gate'
                or safety.level not in (SafetyState.CLEAR, SafetyState.SLOWDOWN_REQUIRED)
                or location.state != LocalizationHealth.OK):
            return False
        if role == 'TRANSPORTER':
            load = node.latest((replacement, 'load'), now_ns, .5)
            if (load is None or load.robot_id != replacement or load.state != LoadState.EMPTY
                    or load.source != LoadState.SOURCE_GROUND_TRUTH or load.in_zone or load.contact):
                return False
        return spec['root_execution_id']
