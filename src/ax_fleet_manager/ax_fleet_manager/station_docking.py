"""Straight entry and exit legs for work stations where two robots stand side by side."""
import math

from ax_corridor_manager.manager import boottime
from ax_corridor_manager.node import recent_robot_transform

from .execution_ids import STATION_ALIGN_SUFFIX, STATION_EXIT_SUFFIX, STATION_ROUND_SUFFIX

# Neither robot can turn between its neighbour and the shelf, and B4 forbids turning while anything is
# within 1.0 m of a lidar. These distances keep the shelf and the partner outside that range in a turn.
ALIGN_DISTANCE_M = 2.1
# A robot docked at a stop that faces this one was 0.99 m in front of the lidar at 2.1 m (w47).
FACING_ALIGN_DISTANCE_M = 2.3
FACING_STOP_RANGE_M = 2.4
EXIT_DISTANCE_M = 2.25
LANE_HALF_WIDTH_M = 1.0
LANE_MARGIN_M = 1.7
# AX_1's corners reach 1.02 m, and the other robot needs room for its own.
PATH_CLEARANCE_M = 1.9
# With the partner docked, the free slot beside it can look just wide enough to the planner, and a robot that
# turns into it is stopped by the shelf (w60). It then goes round the shelf side through this point, which is
# far enough from the shelf to turn.
PARTNER_DISTANCE_M = 1.6
ROUND_SIDE_M, ROUND_BACK_M = 2.6, 1.05
# Only detects a leg that hangs. The way round a docked partner takes 125 s with four robots, and the single
# parking correction that Nav2 may make takes 150 s more (w51). D2 still limits the whole move to 600 s.
LEG_TIMEOUT_S = 360.
TERMINAL = ('ARRIVED', 'ABORTED', 'CANCELED', 'REJECTED', 'UNKNOWN')


def relative(pose, target):
    """Target displacement along and across the robot heading, and the heading difference."""
    dx, dy = target['x'] - pose['x'], target['y'] - pose['y']
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return dx * c + dy * s, dy * c - dx * s, math.remainder(target['yaw'] - pose['yaw'], 2 * math.pi)


def align_pose(target, stops=()):
    """Where the straight line into a stop begins. It is farther back when a facing stop is close."""
    def back(distance):
        return dict(x=target['x'] - distance * math.cos(target['yaw']),
                    y=target['y'] - distance * math.sin(target['yaw']), yaw=target['yaw'])

    near = back(ALIGN_DISTANCE_M)
    facing = any(math.cos(stop['yaw'] - target['yaw']) < 0
                 and math.hypot(stop['x'] - near['x'], stop['y'] - near['y']) < FACING_STOP_RANGE_M
                 for _, stop in stops)
    return back(FACING_ALIGN_DISTANCE_M) if facing else near


def lined_up(pose, target):
    """The direct segment can be driven from here without another manoeuvre."""
    ahead, side, angle = relative(pose, target)
    return -.05 < ahead <= FACING_ALIGN_DISTANCE_M + .1 and abs(side) < .06 and abs(angle) < .05


class StationRoute:
    """Leave the present stop, use the corridor route if there is one, then line up with the next stop."""

    def __init__(self, buffer, clock, navigation, intent, target, stops, corridor_route,
                 *, robots=(), side=None, entrances=None):
        self.buffer, self.clock, self.navigation = buffer, clock, navigation
        self.execution, self.target, self.stops = intent.execution, target, stops
        self.make_route, self.route = corridor_route, None
        self.robots = robots
        # Robots turn at one point per warehouse, so the next one leaves its stop only when the previous one
        # is inside the corridor. A robot that fails there keeps its entry.
        self.side, self.entrances, self.entrance = side, entrances, None
        self.waiting, self.rounding = '', False
        self.phase, self.leg, self.failure, self.interrupted = 'leaving', None, '', False
        self.pose_deadline = boottime() + 2.

    @property
    def corridor_wait_s(self):
        return self.route.corridor_wait_s if self.route is not None else None

    def _pose(self, robot=None):
        item = recent_robot_transform(self.buffer, robot or self.navigation.robot, self.clock.now().nanoseconds)
        if item is None:
            return None
        p, q = item.translation, item.rotation
        return dict(x=p.x, y=p.y, yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))

    def _lane_blocked(self, pose, length):
        """Another robot stands in the straight lane ahead, or its position is unknown."""
        for robot in self.robots:
            if robot == self.navigation.robot:
                continue
            other = self._pose(robot)
            if other is None:
                return True
            ahead, side, _ = relative(pose, other)
            if 0 < ahead < length + LANE_MARGIN_M and abs(side) < LANE_HALF_WIDTH_M:
                return True
        return False

    def _path_blocked(self, pose, goal):
        """Another robot that has not docked yet is ahead near the straight way, or its position is unknown."""
        dx, dy = goal['x'] - pose['x'], goal['y'] - pose['y']
        length = math.hypot(dx, dy)
        if length < .05:
            return False
        for robot in self.robots:
            if robot == self.navigation.robot:
                continue
            other = self._pose(robot)
            if other is None:
                return True
            if self._stop_of(other):
                continue  # It stays there, so Nav2 can plan around it.
            ox, oy = other['x'] - pose['x'], other['y'] - pose['y']
            ahead = (ox * dx + oy * dy) / length
            nearest = min(ahead, length)
            if ahead > 0 and math.hypot(ox - nearest * dx / length, oy - nearest * dy / length) < PATH_CLEARANCE_M:
                return True
        return False

    def _take_entrance(self, pose):
        """Reserve the turning point before the corridor; a move within one warehouse needs none."""
        side = self.side(pose['x']) if self.side else None
        if side is None or side == self.side(self.target['x']):
            return True
        if self.entrances.setdefault(side, self.navigation.robot) != self.navigation.robot:
            return False
        self.entrance = side
        return True

    def _stop_of(self, pose):
        """The stop that a robot stands at, if any."""
        for _, stop in self.stops:
            ahead, side, angle = relative(stop, pose)
            if math.hypot(ahead, side) < .2 and abs(angle) < .15:
                return stop
        return None

    def _way_round(self, pose):
        """A point beyond the shelf when the docked partner stands between this robot and its stop."""
        ahead, side, _ = relative(self.target, pose)
        if ahead < 1.:
            return None
        for robot in self.robots:
            other = None if robot == self.navigation.robot else self._pose(robot)
            stop = self._stop_of(other) if other else None
            if stop is None:
                continue
            along, partner, angle = relative(self.target, stop)
            if (abs(angle) < .1 and abs(along) < .5 and .5 < abs(partner) < PARTNER_DISTANCE_M
                    and side * partner > 0):
                c, s = math.cos(self.target['yaw']), math.sin(self.target['yaw'])
                away = -math.copysign(ROUND_SIDE_M, partner)
                x = self.target['x'] - ROUND_BACK_M * c - away * s
                y = self.target['y'] - ROUND_BACK_M * s + away * c
                start = align_pose(self.target, self.stops)
                return dict(x=x, y=y, yaw=math.atan2(start['y'] - y, start['x'] - x))
        return None

    def _exit_goal(self, pose):
        stop = self._stop_of(pose)
        if stop is None:
            return None
        distance = EXIT_DISTANCE_M - relative(stop, pose)[0]
        return dict(x=pose['x'] + distance * math.cos(pose['yaw']),
                    y=pose['y'] + distance * math.sin(pose['yaw']), yaw=pose['yaw'])

    def _fail(self, reason):
        self.failure, self.phase = self.failure or reason, 'failed'
        return self.phase

    def _submit(self, suffix, goal, stop_profile):
        self.leg = self.execution['execution_id'] + suffix
        self.leg_deadline = boottime() + LEG_TIMEOUT_S
        try:
            self.navigation.submit(execution_id=self.leg, assignment_id=self.execution['assignment_id'],
                                   assignment_generation=self.execution['assignment_generation'],
                                   precise_stop=stop_profile, **goal)
        except (RuntimeError, ValueError) as error:
            self._fail(f'STATION_LEG_SUBMIT:{error}')

    def _leg_finished(self):
        """Return true only after arrival and a confirmed stop."""
        row = self.navigation.get_execution(self.leg)
        state = row['state'] if row else 'UNKNOWN'
        if state not in TERMINAL:
            if boottime() >= self.leg_deadline:
                self.abort('STATION_LEG_TIMEOUT')
            return False
        if state != 'ARRIVED':
            self._fail(f'STATION_LEG_{state}')
            return False
        return self.navigation.recovery_status(self.leg)['stopped_after_terminal']

    def advance(self):
        if self.interrupted and self.phase in ('leaving', 'aligning'):
            return self._fail(self.failure)
        if self.phase in ('leaving', 'aligning') and self.leg is not None:
            if not self._leg_finished():
                return self.phase
            self.leg = None
            if self.rounding:
                self.rounding = False
                self._submit(STATION_ALIGN_SUFFIX, align_pose(self.target, self.stops), 'destination')
                return self.phase
            self.phase = 'routing' if self.phase == 'leaving' else 'ready'
        elif self.phase == 'leaving':
            pose = self._pose()
            if pose is None:
                return self._fail('STATION_POSE_UNAVAILABLE') if boottime() >= self.pose_deadline else self.phase
            if lined_up(pose, self.target):
                self.phase = 'ready'
            else:
                goal = self._exit_goal(pose)
                if goal is None:
                    self.phase = 'routing'
                elif self._lane_blocked(pose, math.hypot(goal['x'] - pose['x'], goal['y'] - pose['y'])):
                    self.waiting = 'EXIT_LANE_OCCUPIED'
                elif not self._take_entrance(pose):
                    self.waiting = 'ENTRANCE_OCCUPIED'
                else:
                    self.waiting = ''
                    self._submit(STATION_EXIT_SUFFIX, goal, 'leave')
        elif self.phase == 'routing':
            if self.interrupted and self.route is None:
                return self._fail(self.failure)
            if self.route is None:
                self.route = self.make_route()
            progress = 'ready' if self.route is None else self.route.advance()
            if self.entrance and (self.route is None or self.route.entered):
                self.entrances.pop(self.entrance)
                self.entrance = None
            if progress == 'failed':
                return self._fail(self.route.failure or 'D3_ROUTE_FAILED')
            if progress == 'ready':
                if self.interrupted:
                    return self._fail(self.failure)
                pose = self._pose()
                if pose is not None and lined_up(pose, self.target):
                    self.phase = 'ready'
                    return self.phase
                # Partners that move to another stop in one warehouse start side by side. The one in front goes first.
                if self.route is None and (pose is None or self._path_blocked(pose, align_pose(self.target, self.stops))):
                    self.waiting = 'ALIGN_PATH_OCCUPIED'
                    return self.phase
                self.waiting = ''
                self.phase = 'aligning'
                way_round = self._way_round(pose) if pose is not None else None
                if way_round:
                    self.rounding = True
                    self._submit(STATION_ROUND_SUFFIX, way_round, False)
                    return self.phase
                self._submit(STATION_ALIGN_SUFFIX, align_pose(self.target, self.stops), 'destination')
        return self.phase

    def abort(self, reason):
        if self.phase in ('ready', 'failed') or self.interrupted:
            return
        self.interrupted, self.failure = True, reason
        if self.phase == 'routing' and self.route is not None:
            self.route.abort(reason)
        elif self.leg is not None:
            self.navigation.inhibit_execution(self.leg, reason)

    def inhibit_owned_goals(self, reason):
        if self.leg is not None:
            self.navigation.inhibit_execution(self.leg, reason)
        if self.route is not None:
            self.route.inhibit_owned_goals(reason)

    def close(self):
        if self.route is not None:
            self.route.close()
