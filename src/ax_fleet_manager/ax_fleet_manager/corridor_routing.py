"""Prepare the guarded part of a D2 navigation before its final D1 goal."""
import math
from pathlib import Path

from ax_corridor_manager.crossing import CorridorCrossing
from ax_corridor_manager.manager import boottime
from ax_corridor_manager.node import recent_robot_transform, recent_robot_x
from ax_corridor_manager.policy import load_policy
from ax_environment.regions import parse_regions
from tf2_ros import Buffer, TransformListener

from .execution_ids import (CORRIDOR_APPROACH_SUFFIX, CORRIDOR_CROSSING_SUFFIX, CORRIDOR_LINE_UP_SUFFIX,
                            CORRIDOR_SETTLE_SUFFIX)
from .ports import PortError


ORIGIN_OBSERVATION_LIMIT_S = 2.0
# Turning at the entrance smears the walls in the costmap, and Nav2 then plans through another corridor.
ENTRY_HEADING_LIMIT_RAD = .15
# A robot that turns toward the corridor inside the 1.5 m approach zone counts as approaching without a grant,
# and A4 stops it mid-turn. AX_1's corners reach 1.02 m, which leaves .53 m for the arrival tolerance and
# the pose uncertainty when the goal is 3.05 m from the corridor (.28 m was not enough in one Gazebo run).
LINE_UP_DISTANCE_M = 3.05
# A docking line that starts closer than this to the exit is entered under the same grant. AX_2 turning 3.1 m
# from the exit still covered the exit goal of the next robot, which found no path inside the corridor (w56).
SETTLE_DISTANCE_M = 3.4
# Counts the wait for the robot ahead (up to 175 s with its docking line) and the own crossing and docking
# line (195 s). D2 still limits the whole move to 600 s.
CROSSING_TIMEOUT_S = 480.0
LINE_UP_SIDE_LIMIT_M = .30


class CorridorRouter:
    """Use the same approved lane rules and map geometry as the D3 grant server."""

    def __init__(self, node, regions_file, policy_file, task_topic, map_revision):
        """Check the approved policy and bind the shared fleet TF listener."""
        data = Path(regions_file).read_bytes()
        self.regions = parse_regions(data.decode('utf-8'))
        if self.regions['map_revision'] != map_revision or map_revision != 3:
            raise ValueError('D2 corridor routing requires warehouse map revision 3')
        _, rules, self.emergency_destinations = load_policy(
            policy_file, data, self.regions, use_sim_time=node.get_parameter('use_sim_time').value,
            task_topic=task_topic,
        )
        if len(rules) != 3 or set(rules.values()) != {'west', 'east', 'emergency'}:
            raise ValueError('D2 requires an approved policy with three distinct lane rules')
        self.by_entrance = {rule: corridor for corridor, rule in rules.items()}
        self.bounds = {
            row['id']: row['bounds'] for row in self.regions['regions'] if row['id'] in rules
        }
        exits = {(bounds[0], bounds[2]) for bounds in self.bounds.values()}
        if len(exits) != 1:
            raise ValueError('D2 requires shared west and east warehouse boundaries')
        self.west, self.east = exits.pop()
        self.node = node
        self.entrances = {}
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def robot_x(self, robot):
        """Read a fresh map position for route selection."""
        return recent_robot_x(self.buffer, robot, self.node.get_clock().now().nanoseconds)

    def select(self, origin_x, target_x, target_id):
        """Select by crossing direction or by a registered emergency destination."""
        sides = [self.side(x) for x in (origin_x, target_x)]
        if None in sides:
            raise PortError('D3_ROUTE_SIDE_UNAVAILABLE', uncertain=False)
        entry, exit_side = sides
        if entry == exit_side:
            return None
        rule = 'emergency' if target_id in self.emergency_destinations else entry
        return self.by_entrance[rule], entry

    def side(self, x):
        if x is None or not math.isfinite(x) or self.west <= x <= self.east:
            return None
        return 'west' if x < self.west else 'east'

    def prepare(self, navigation, intent, pose, lane=None):
        """Build a passage only for a goal across the warehouse boundary; lane is where a docking line starts."""
        origin = self.robot_x(navigation.robot)
        if self.side(pose['x']) is None:
            raise PortError('D3_ROUTE_SIDE_UNAVAILABLE', uncertain=False)
        if self.side(origin) is None:
            return AwaitRouteOrigin(self, navigation, intent, pose, lane)
        return self._prepare_from(origin, navigation, intent, pose, lane)

    def _prepare_from(self, origin, navigation, intent, pose, lane=None):
        choice = self.select(origin, pose['x'], intent.args['location_id'])
        if choice is None:
            return None
        corridor, side = choice
        return RoutePreparation(self.node, navigation, self.regions, self.bounds[corridor],
                                corridor, side, intent.execution, self.buffer, lane)

    def close(self):
        """Detach the fleet pose listener."""
        self.listener.unregister()


class AwaitRouteOrigin:
    """Wait briefly for a fresh warehouse-side observation before choosing a route."""

    def __init__(self, router, navigation, intent, pose, lane=None):
        self.router, self.navigation, self.intent, self.pose = router, navigation, intent, pose
        self.lane = lane
        self.deadline = boottime() + ORIGIN_OBSERVATION_LIMIT_S
        self.route = None
        self.failure = ''

    @property
    def corridor_wait_s(self):
        return self.route.corridor_wait_s if self.route is not None else None

    @property
    def entered(self):
        return self.route is not None and self.route.entered

    def advance(self):
        if self.route is not None:
            progress = self.route.advance()
            self.failure = self.route.failure
            return progress
        if self.failure or boottime() >= self.deadline:
            self.failure = self.failure or 'D3_ROUTE_SIDE_UNAVAILABLE'
            return 'failed'
        origin = self.router.robot_x(self.navigation.robot)
        if self.router.side(origin) is None:
            return 'waiting_for_origin'
        self.route = self.router._prepare_from(origin, self.navigation, self.intent, self.pose, self.lane)
        return 'ready' if self.route is None else 'approaching'

    def abort(self, reason):
        if self.route is None:
            self.failure = reason
        else:
            self.route.abort(reason)

    def close(self):
        if self.route is not None:
            self.route.close()

    def inhibit_owned_goals(self, reason):
        if self.route is not None:
            self.route.inhibit_owned_goals(reason)


class RoutePreparation:
    """Approach, stop, cross under D3 authority and leave the final goal to D2."""

    def __init__(self, node, navigation, regions, bounds, corridor, side, execution, tf_buffer,
                 lane=None):
        """Bind independent D1 approach and crossing legs to one D2 assignment."""
        self.navigation = navigation
        self.buffer = tf_buffer
        self.clock = node.get_clock()
        self.assignment = {key: execution[key]
                           for key in ('assignment_id', 'assignment_generation')}
        self.line_up_id = execution['execution_id'] + CORRIDOR_LINE_UP_SUFFIX
        self.approach_id = execution['execution_id'] + CORRIDOR_APPROACH_SUFFIX
        west, south, east, north = bounds
        # Turning into a docking lane this close to the exit faces the corridor again, so the grant is kept for it.
        beyond = None if lane is None else (lane['x'] - east if side == 'west' else west - lane['x'])
        settle = ((execution['execution_id'] + CORRIDOR_SETTLE_SUFFIX, lane)
                  if beyond is not None and beyond < SETTLE_DISTANCE_M else None)
        self.crossing = CorridorCrossing(
            node, navigation, regions, corridor, side,
            execution_id=execution['execution_id'] + CORRIDOR_CROSSING_SUFFIX,
            **self.assignment, timeout_s=CROSSING_TIMEOUT_S, tf_buffer=tf_buffer, settle=settle,
        )
        x, yaw = (west - 1.8, 0.0) if side == 'west' else (east + 1.8, math.pi)
        self.approach = {'x': x, 'y': (south + north) / 2, 'yaw': yaw}
        line_up_x = west - LINE_UP_DISTANCE_M if side == 'west' else east + LINE_UP_DISTANCE_M
        self.line_up = {**self.approach, 'x': line_up_x}
        self.lined_up = self.line_up_sent = False
        self.deadline = boottime() + 190.0
        self.phase = 'approaching'
        self.failure = ''
        self.approach_sent = False
        self.staging_stop = False
        self.interrupted = False
        self.entry_started_ns = None
        self.entry_last_ns = None
        self.entry_clock_valid = True
        self.corridor_wait_s = None

    @property
    def entered(self):
        """B3 has seen the robot inside the corridor."""
        return self.crossing.entered

    def abort(self, reason):
        """Stop the preparation without sending the final destination goal."""
        if self.phase not in ('ready', 'failed') and not self.interrupted:
            self.interrupted = True
            self.failure = reason
            self.crossing.abort(reason)

    def inhibit_owned_goals(self, reason):
        self.navigation.inhibit_execution(self.line_up_id, reason)
        self.navigation.inhibit_execution(self.approach_id, reason)
        self.navigation.inhibit_execution(self.crossing.execution_id, reason)

    def advance(self):
        """Advance on the LiveDevNode executor without blocking callbacks."""
        if self.phase == 'approaching':
            if boottime() >= self.deadline and not self.interrupted:
                self.abort('D3_APPROACH_TIMEOUT')
            if self._advance_line_up():
                self._advance_approach()
        if self.phase == 'crossing':
            waiting_for_grant = self.crossing.phase == 'entry'
            if waiting_for_grant:
                self._observe_wait_clock(self.clock.now().nanoseconds)
            progress = self.crossing.advance()
            if waiting_for_grant and self.crossing.grant_id:
                stamp = self.clock.now().nanoseconds
                self._observe_wait_clock(stamp)
                if self.entry_clock_valid:
                    self.corridor_wait_s = (stamp - self.entry_started_ns) / 1e9
            if progress == 'released':
                self.phase = 'ready'
            elif progress == 'failed':
                self.failure = self.crossing.failure
                self.phase = 'failed'
            elif progress == 'stopping' and boottime() >= self.crossing.deadline:
                self.navigation.inhibit_execution(self.crossing.execution_id, 'D3_CROSSING_RESULT_UNCONFIRMED')
                self.failure = self.crossing.failure or 'D3_CROSSING_RESULT_UNCONFIRMED'
                self.phase = 'failed'
        return self.phase

    def _observe_wait_clock(self, stamp):
        if stamp <= 0 or (self.entry_last_ns is not None and stamp < self.entry_last_ns):
            self.entry_clock_valid = False
        if self.entry_started_ns is None:
            self.entry_started_ns = stamp
        self.entry_last_ns = stamp

    def _advance_line_up(self):
        """Turn toward the corridor before entering its approach zone; true once that is done."""
        if self.lined_up:
            return True
        if not self.line_up_sent:
            if self.interrupted:
                self.phase = 'failed'
                return False
            transform = self._transform()
            if transform is None:
                return False
            if (abs(transform.translation.y - self.approach['y']) < LINE_UP_SIDE_LIMIT_M
                    and self._faces_corridor()):
                self.lined_up = True
                return True
            self.line_up_sent = True
            try:
                self.navigation.submit(execution_id=self.line_up_id, **self.assignment, **self.line_up)
            except (RuntimeError, ValueError) as error:
                self.failure = f'D3_LINE_UP_SUBMIT:{error}'
                self.phase = 'failed'
            return False
        row = self.navigation.get_execution(self.line_up_id)
        state = row['state'] if row else 'UNKNOWN'
        if self.interrupted:
            if state not in self.crossing.TERMINAL_NAV:
                self.navigation.inhibit_execution(self.line_up_id, self.failure)
            self.phase = 'failed'
        elif state in self.crossing.TERMINAL_NAV and state != 'ARRIVED':
            self.failure = f'D3_LINE_UP_{state}'
            self.phase = 'failed'
        elif state == 'ARRIVED':
            self.lined_up = self.navigation.recovery_status(self.line_up_id)['stopped_after_terminal']
        return self.lined_up

    def _transform(self):
        return recent_robot_transform(self.buffer, self.navigation.robot, self.clock.now().nanoseconds)

    def _faces_corridor(self):
        transform = self._transform()
        if transform is None:
            return False
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return abs(math.remainder(yaw - self.approach['yaw'], 2 * math.pi)) < ENTRY_HEADING_LIMIT_RAD

    def _advance_approach(self):
        at_entrance = self.crossing.approach_observed()
        if not self.approach_sent:
            if self.interrupted:
                self.phase = 'failed'
            elif at_entrance and self._faces_corridor():
                self.phase = 'crossing'
            else:
                self.approach_sent = True
                try:
                    self.navigation.submit(execution_id=self.approach_id, **self.assignment,
                                           staging_for=self.crossing.execution_id, **self.approach)
                except (RuntimeError, ValueError) as error:
                    self.failure = f'D3_APPROACH_SUBMIT:{error}'
                    self.phase = 'failed'
            return

        row = self.navigation.get_execution(self.approach_id)
        state = row['state'] if row else 'UNKNOWN'
        if self.interrupted and state not in self.crossing.TERMINAL_NAV:
            self.navigation.inhibit_execution(self.approach_id, self.failure)
            self.phase = 'failed'
            return
        staged = at_entrance and self._faces_corridor()
        if state == 'ACTIVE' and (staged or self.interrupted):
            self.staging_stop = staged
            try:
                self.navigation.cancel(self.approach_id)
            except (RuntimeError, ValueError) as error:
                self.failure = self.failure or f'D3_APPROACH_CANCEL:{error}'
                self.phase = 'failed'
                return
        if state not in self.crossing.TERMINAL_NAV:
            return
        if state not in ('ARRIVED', 'CANCELED') or (state == 'CANCELED' and not self.staging_stop):
            self.failure = self.failure or f'D3_APPROACH_{state}'
            self.phase = 'failed'
            return
        if not self.navigation.recovery_status(self.approach_id)['stopped_after_terminal']:
            if self.interrupted:
                self.phase = 'failed'
            return
        if self.interrupted or not at_entrance:
            self.failure = self.failure or 'D3_ENTRANCE_NOT_CONFIRMED'
            self.phase = 'failed'
        else:
            if state == 'CANCELED':
                self.crossing.staged_after_cancel(self.approach_id)
            self.phase = 'crossing'

    def close(self):
        """Dispose of this preparation's observation streams."""
        self.crossing.close()
