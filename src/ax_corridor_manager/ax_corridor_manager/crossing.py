"""
검증된 D3 통로 허가를 사용해 D1 주행을 단계적으로 진행한다.

B3 통로 관측과 D3 허가·소유자·revision을 모두 확인한 뒤에만 진입·주행·이탈을
요청한다. 관측이 stale이거나 허가가 사라지면 주행을 계속하지 않고 정지·실패 상태로
남겨 안전한 재검토가 가능하도록 한다. 이 파일은 주행 명령을 직접 우회하지 않고
기존 D1 client와 A4 정지 경계를 통해서만 요청을 전달한다.
"""

import math
from uuid import uuid4

from ax_corridor_manager.manager import boottime
from ax_corridor_manager.node import recent_robot_x, STATE_QOS
from ax_interfaces.msg import (
    CorridorObservation,
    CorridorObservationList,
    CorridorState,
    CorridorStateList,
)
from ax_interfaces.srv import ReleaseCorridor, RequestCorridorEntry
from tf2_ros import Buffer, TransformListener


def stamp_ns(meta):
    """
    정규화된 ROS header 시각을 nanosecond로 바꾼다.

    잘못된 sec/nanosec는 0으로 반환해 미래·비정상 시각이 신선한 근거로 사용되지
    않도록 한다.
    """
    stamp = meta.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Evidence:
    """
    ROS 시각과 단조 시각으로 하나의 순서 있는 STATE 근거를 관리한다.

    같은 source session의 revision·stamp가 뒤로 가거나 retired session이 다시 오면
    무시하고, invalid·stale·미래 관측은 통로 허가 근거로 사용하지 않는다.
    """

    def __init__(self, node, source, ttl):
        """Track the source's current session and last accepted sample."""
        self.node, self.source, self.ttl = node, source, ttl
        self.cursor = None
        self.retired = set()
        self.sample = None
        self.sample_received = None
        self.pending = None

    def fresh(self, meta):
        """출처·schema·revision·송신 시각이 현재 TTL 안인지 확인한다."""
        stamp = stamp_ns(meta)
        return (
            meta.valid
            and meta.schema_version == 1
            and meta.source_id == self.source
            and bool(meta.source_session_id)
            and meta.revision > 0
            and stamp > 0
            and 0 <= self.node.get_clock().now().nanoseconds - stamp < self.ttl * 1e9
        )

    def receive(self, message):
        """
        새 관측을 순서대로 반영하고 명시적 invalidation은 기존 근거를 지운다.

        아직 도착하지 않은 /clock보다 미래인 관측은 즉시 승인하지 않고 pending으로
        보류하여, executor 처리 순서 때문에 안전 기준이 흔들리지 않게 한다.
        """
        meta = message.meta
        if meta.source_id != self.source or meta.source_session_id in self.retired:
            return
        cursor = meta.source_session_id, meta.revision, stamp_ns(meta)
        if (
            not meta.valid
            or meta.schema_version != 1
            or not cursor[0]
            or not cursor[1]
            or not cursor[2]
        ):
            self.sample = None
            self.pending = None
            return
        if self.pending:
            queued = self.pending[2]
            if cursor[0] == queued[0] and (
                cursor == queued or cursor[1] < queued[1] or cursor[2] < queued[2]
            ):
                return
        if self.cursor and cursor[0] == self.cursor[0]:
            if cursor == self.cursor or cursor[1] < self.cursor[1] or cursor[2] < self.cursor[2]:
                return
        received = boottime()
        if cursor[2] > self.node.get_clock().now().nanoseconds:
            # Another node can see the next /clock tick before this executor does.
            # Wait for that tick and keep only the independently fresh accepted sample.
            if self.cursor and cursor[0] != self.cursor[0]:
                self.retired.add(self.cursor[0])
                self.sample = None
            self.pending = message, received, cursor
            return
        self._accept(message, received, cursor)

    def _accept(self, message, received, cursor):
        self.pending = None
        if self.cursor and cursor[0] != self.cursor[0]:
            self.retired.add(self.cursor[0])
        elif self.cursor and cursor[2] == self.cursor[2]:
            received = self.sample_received
        self.cursor = cursor
        self.sample = message
        self.sample_received = received

    def current(self):
        """ROS·단조 시각 freshness가 모두 유효할 때만 현재 관측을 반환한다."""
        if self.pending:
            message, received, cursor = self.pending
            if boottime() - received >= self.ttl:
                self.pending = None
            elif cursor[2] <= self.node.get_clock().now().nanoseconds:
                self._accept(message, received, cursor)
        if self.sample:
            if boottime() - self.sample_received < self.ttl and self.fresh(self.sample.meta):
                return self.sample
        return None


class CorridorCrossing:
    """
    한 통로의 진입·주행·이탈을 관리하는 D1 executor용 상태 기계다.

    ``advance()``가 관측과 service 응답을 한 단계씩 처리하며, abort·timeout·허가
    상실 시에는 다음 poll에서 정지 절차로 들어간다. grant ID와 corridor revision을
    확인하지 못한 상태에서는 진입·주행·해제를 허용하지 않는다.
    """

    TRANSIENT_ENTRY_REASONS = {
        'ASSIGNMENT_STALE',
        'STOP_NOT_CONFIRMED',
        'WAITING_TURN',
        'CORRIDOR_BLOCKED',
    }
    TRANSIENT_EXIT_REASONS = {'EXIT_NOT_CONFIRMED', 'CORRIDOR_BLOCKED'}
    TERMINAL_NAV = {'ARRIVED', 'REJECTED', 'ABORTED', 'CANCELED', 'UNKNOWN'}

    def __init__(
        self,
        node,
        navigation,
        regions,
        corridor_id,
        entrance,
        *,
        execution_id,
        assignment_id,
        assignment_generation,
        timeout_s=210.0,
        tf_buffer=None,
        settle=None,
    ):
        """Use the same approved rev3 region catalog that B3 and D3 load."""
        if (
            regions.get('approved') is not True
            or regions.get('frame_id') != 'map'
            or regions.get('map_revision') != 3
            or entrance not in ('west', 'east')
            or not math.isfinite(timeout_s)
            or timeout_s <= 0
        ):
            raise ValueError('Approved warehouse rev3 regions and an entrance side are required')
        if not execution_id or not assignment_id or assignment_generation <= 0:
            raise ValueError('Execution and current assignment IDs are required')
        if navigation.get_execution(execution_id) is not None:
            raise ValueError('Use a new D1 execution ID to request a new crossing')
        self.corridors = {
            row['id']: row['bounds'] for row in regions['regions'] if row['kind'] == 'corridor'
        }
        if corridor_id not in self.corridors:
            raise ValueError('Corridor must be in the approved regions')
        west, south, east, north = self.corridors[corridor_id]
        self.entrance = entrance
        self.departure = 'east' if entrance == 'west' else 'west'
        if entrance == 'west':
            self.target = east + 2.1, (south + north) / 2, 0.0
        else:
            self.target = west - 2.1, (south + north) / 2, math.pi
        # (execution ID, goal) driven after the passage and before the release,
        # so the robot may face the corridor again while it lines up with a stop beside the exit.
        self.settle = settle
        self.node, self.navigation = node, navigation
        self.corridor_id, self.robot = corridor_id, navigation.robot
        self.execution_id, self.assignment_id = execution_id, assignment_id
        self.assignment_generation = assignment_generation
        self.deadline = boottime() + timeout_s
        self.phase, self.failure, self.grant_id = 'entry', '', ''
        self.grant_revision = 0
        self.staged_stop_id = ''
        self.entered = False
        self.pending = None
        self.request_id = uuid4().hex
        self.next_attempt = 0.0
        self.last_denial = ''
        self.observations = Evidence(node, 'b3_corridor_observer', 1.0)
        self.permits = Evidence(node, 'd3_corridor_manager', 3.0)
        self.entry = node.create_client(RequestCorridorEntry, '/ax/fleet/corridor/request_entry')
        self.release = node.create_client(ReleaseCorridor, '/ax/fleet/corridor/release')
        self.tf_buffer = tf_buffer if tf_buffer is not None else Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node) if tf_buffer is None else None
        self.subscriptions = [
            node.create_subscription(
                CorridorObservationList,
                f'/ax/{self.robot}/perception/corridor_observation',
                self._observe,
                STATE_QOS,
            ),
            node.create_subscription(
                CorridorStateList,
                '/ax/fleet/corridor/state',
                self.permits.receive,
                STATE_QOS,
            ),
        ]

    def _observe(self, message):
        if message.robot_id == self.robot:
            self.observations.receive(message)

    def _observation(self):
        message = self.observations.current()
        if message is None or message.meta.header.frame_id != 'map':
            return CorridorObservation.UNKNOWN
        states = {}
        for row in message.observations:
            if (
                row.corridor_id in states
                or row.robot_id != self.robot
                or not row.position_valid
                or row.meta.source_session_id != message.meta.source_session_id
                or row.meta.header.frame_id != 'map'
                or not self.observations.fresh(row.meta)
            ):
                return CorridorObservation.UNKNOWN
            states[row.corridor_id] = row.observation
        if set(states) != set(self.corridors) or any(
            value != CorridorObservation.OUTSIDE
            for key, value in states.items()
            if key != self.corridor_id
        ):
            return CorridorObservation.UNKNOWN
        return states[self.corridor_id]

    def _permit(self):
        message = self.permits.current()
        if message is None:
            return None
        rows = [row for row in message.corridors if row.corridor_id == self.corridor_id]
        return rows[0] if len(rows) == 1 else None

    def _side(self):
        x = recent_robot_x(self.tf_buffer, self.robot, self.node.get_clock().now().nanoseconds)
        west, _, east, _ = self.corridors[self.corridor_id]
        if x is None or west <= x <= east:
            return None
        return 'west' if x < west else 'east'

    def approach_observed(self):
        """B3 접근 관측을 알려 호출자가 허가 요청 전에 정지할 수 있게 한다."""
        return self._observation() == CorridorObservation.APPROACHING

    def staged_after_cancel(self, execution_id):
        """취소된 접근의 정지 실행 ID를 다음 D1 통로 주행에 연결한다."""
        if self.phase != 'entry' or not execution_id:
            raise ValueError('A staging stop must be bound before entry')
        self.staged_stop_id = execution_id

    def _owns(self, states):
        row = self._permit()
        return (
            row is not None
            and row.state in states
            and row.owner_robot_id == self.robot
            and row.active_grant_id == self.grant_id
            and row.corridor_revision >= self.grant_revision
        )

    def _service(self, client, request, ready):
        now = boottime()
        if self.pending is not None:
            if self.pending.done():
                pending = self.pending
                self.pending = None
                if not pending.cancelled() and pending.exception() is None:
                    return pending.result()
                return None
            if now < self.next_attempt:
                return None
            client.remove_pending_request(self.pending)
            self.pending = None
        if ready and now >= self.next_attempt and client.service_is_ready():
            self.pending = client.call_async(request)
            self.next_attempt = now + 1.0
        return None

    def _retry(self, reason):
        self.request_id = uuid4().hex
        self.last_denial = reason
        self.next_attempt = boottime() + 0.35

    def _fail(self, reason):
        self.failure = reason
        self.phase = 'stopping' if self.phase == 'driving' else 'failed'

    def abort(self, reason):
        """다음 poll에서 진행 중인 통로를 정지시키고 grant 기록은 보존한다."""
        if self.phase not in ('released', 'failed', 'stopping'):
            self._fail(reason)

    def advance(self):
        """
        현재 관측과 service 응답으로 상태를 한 단계 진행한다.

        실패한 통로는 허가를 지운 뒤 새 주행으로 바꾸지 않고 실패 상태에 남겨,
        재허가·재관측 없이 작업이 계속되는 안전 우회를 막는다.
        """
        if self.phase in ('released', 'failed'):
            return self.phase
        if self.phase != 'stopping' and boottime() >= self.deadline:
            detail = f' ({self.last_denial})' if self.last_denial else ''
            self._fail(f'corridor {self.phase} timed out{detail}')
        position = self._observation()
        approaching = position == CorridorObservation.APPROACHING
        side = self._side() if self.phase in ('entry', 'reserved') and approaching else None
        if side and side != self.entrance:
            self._fail('robot is at the opposite entrance')
        if self.phase == 'entry':
            request = RequestCorridorEntry.Request(
                corridor_id=self.corridor_id,
                robot_id=self.robot,
                request_id=self.request_id,
            )
            result = self._service(self.entry, request, side == self.entrance)
            if result and result.granted and result.grant_id and result.corridor_revision:
                self.grant_id, self.grant_revision = result.grant_id, result.corridor_revision
                self.phase = 'reserved'
            elif result and result.reason_code in self.TRANSIENT_ENTRY_REASONS:
                self._retry(result.reason_code)
            elif result:
                self._fail(result.reason_code or 'invalid corridor grant')
        if (
            self.phase == 'reserved'
            and side == self.entrance
            and self._owns((CorridorState.RESERVED,))
        ):
            self._start_navigation()
        if self.phase in ('driving', 'stopping'):
            self._drive(position)
        if self.phase == 'exit':
            self._exit(position)
        return self.phase

    def _start_navigation(self):
        x, y, yaw = self.target
        request = {
            'execution_id': self.execution_id,
            'assignment_id': self.assignment_id,
            'assignment_generation': self.assignment_generation,
            'x': x,
            'y': y,
            'yaw': yaw,
        }
        try:
            if self.staged_stop_id:
                if not self.navigation.recovery_status(self.staged_stop_id)['drive_allowed']:
                    return
                self.navigation.submit_corridor_crossing(
                    **request,
                    previous_execution_id=self.staged_stop_id,
                    grant_id=self.grant_id,
                    permit_current=lambda: self._owns((CorridorState.RESERVED,)),
                )
            else:
                self.navigation.submit(**request)
        except (RuntimeError, ValueError) as error:
            self._fail(str(error))
        else:
            self.phase = 'driving'

    def _drive(self, position):
        row = self.navigation.get_execution(self.execution_id)
        state = row['state'] if row else 'UNKNOWN'
        if self.phase == 'driving':
            valid_positions = (CorridorObservation.APPROACHING, CorridorObservation.INSIDE)
            if self.entered:
                valid_positions += (CorridorObservation.OUTSIDE,)
            if (
                not self._owns((CorridorState.RESERVED, CorridorState.OCCUPIED))
                or position not in valid_positions
            ):
                self._fail('fresh corridor authority lost')
            self.entered |= position == CorridorObservation.INSIDE
        if self.phase == 'stopping':
            if state == 'ACTIVE':
                self.navigation.cancel(self.execution_id)
            elif state in self.TERMINAL_NAV:
                self.phase = 'failed'
        elif state == 'ARRIVED' and self.entered and self.settle:
            self._settle()
        elif state == 'ARRIVED' and self.entered:
            self.phase = 'exit'
            self._retry('')
        elif state in self.TERMINAL_NAV:
            self.failure = 'no B3 INSIDE evidence' if state == 'ARRIVED' else state
            self.phase = 'failed'

    def _settle(self):
        """Continue to the stop beside the exit under the same grant once the robot stopped."""
        if not self.navigation.recovery_status(self.execution_id)['stopped_after_terminal']:
            return
        execution_id, goal = self.settle
        try:
            self.navigation.submit(execution_id=execution_id, assignment_id=self.assignment_id,
                                   assignment_generation=self.assignment_generation,
                                   precise_stop='destination', **goal)
        except (RuntimeError, ValueError) as error:
            self._fail(str(error))
        else:
            self.execution_id, self.settle = execution_id, None

    def _exit(self, position):
        ready = (
            position == CorridorObservation.OUTSIDE
            and self._side() == self.departure
            and self.navigation.stopped_after_arrival(self.execution_id)
        )
        request = ReleaseCorridor.Request(
            corridor_id=self.corridor_id,
            robot_id=self.robot,
            grant_id=self.grant_id,
            request_id=self.request_id,
        )
        result = self._service(self.release, request, ready)
        if result and result.accepted:
            self.phase = 'released'
        elif result and result.reason_code in self.TRANSIENT_EXIT_REASONS:
            self._retry(result.reason_code)
        elif result:
            self._fail(result.reason_code or 'invalid corridor release response')

    def close(self):
        """Dispose subscriptions and services once the caller has finished polling."""
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.node.destroy_client(self.entry)
        self.node.destroy_client(self.release)
        if self.tf_listener is not None:
            self.tf_listener.unregister()
