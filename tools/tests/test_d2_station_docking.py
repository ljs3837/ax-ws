"""Straight entry and exit legs of a work station, without ROS transport."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'src/ax_fleet_manager'), str(ROOT / 'src/ax_corridor_manager')]

from builtin_interfaces.msg import Time as Stamp
from rclpy.time import Time

from ax_fleet_manager.station_docking import ALIGN_DISTANCE_M, StationRoute, align_pose, lined_up

STOP = dict(x=14.4, y=0., yaw=0.)
SOURCE = dict(x=-3.15, y=-3.6, yaw=0.)


class Navigation:
    robot = 'robot_1'

    def __init__(self):
        self.goals, self.state, self.stopped, self.inhibited = [], 'ACTIVE', False, []

    def submit(self, **goal):
        self.goals.append(goal)
        self.state, self.stopped = 'ACTIVE', False

    def get_execution(self, _):
        return dict(state=self.state)

    def recovery_status(self, _):
        return dict(stopped_after_terminal=self.stopped)

    def inhibit_execution(self, key, reason):
        self.inhibited.append((key, reason))
        self.state = 'UNKNOWN'


class Corridor:
    corridor_wait_s = 2.5
    failure = ''
    entered = False

    def __init__(self):
        self.steps, self.aborted, self.closed = ['approaching', 'crossing', 'ready'], '', False

    def advance(self):
        return 'failed' if self.aborted else self.steps.pop(0)

    def abort(self, reason):
        self.aborted = self.failure = reason

    def close(self):
        self.closed = True


def make(pose, target=STOP, corridor=None, age=0., others=(), **options):
    navigation = Navigation()

    def lookup(_, frame, __):
        name = frame.split('/')[0]
        point = pose if name == 'robot_1' else dict(others)[name]
        return SimpleNamespace(
            header=SimpleNamespace(stamp=Stamp(sec=10)), transform=SimpleNamespace(
                translation=SimpleNamespace(x=point['x'], y=point['y']),
                rotation=SimpleNamespace(x=0., y=0., z=math.sin(point['yaw'] / 2), w=math.cos(point['yaw'] / 2))))

    clock = SimpleNamespace(now=lambda: Time(seconds=10 + age))
    intent = SimpleNamespace(execution=dict(execution_id='run', assignment_id='asg', assignment_generation=1))
    route = StationRoute(SimpleNamespace(lookup_transform=lookup), clock, navigation, intent, target,
                         [('MANIPULATOR', SOURCE)], lambda: corridor,
                         robots=('robot_1', *dict(others)), **options)
    return route, navigation


def test_leaves_straight_then_crosses_then_lines_up_behind_the_stop():
    corridor = Corridor()
    route, navigation = make(dict(x=-3.1, y=-3.62, yaw=.02), corridor=corridor)
    assert route.advance() == 'leaving'
    leave, = navigation.goals
    assert leave['execution_id'] == 'run:station-exit' and leave['precise_stop'] == 'leave'
    assert leave['yaw'] == pytest.approx(.02) and leave['x'] == pytest.approx(-.90, abs=.01)
    navigation.state = 'ARRIVED'
    assert route.advance() == 'leaving' and len(navigation.goals) == 1  # moving robots stay on this leg
    navigation.stopped = True
    assert [route.advance() for _ in range(4)] == ['routing', 'routing', 'routing', 'aligning']
    align = navigation.goals[-1]
    assert align['execution_id'] == 'run:station-align' and align['precise_stop'] == 'destination'
    assert (align['x'], align['y'], align['yaw']) == (pytest.approx(14.4 - ALIGN_DISTANCE_M), 0., 0.)
    navigation.state, navigation.stopped = 'ARRIVED', True
    assert route.advance() == 'ready' and route.corridor_wait_s == 2.5


def test_already_lined_up_robot_needs_no_extra_leg():
    route, navigation = make(dict(x=13.3, y=.03, yaw=-.02))
    assert route.advance() == 'ready' and not navigation.goals
    assert not lined_up(dict(x=13.3, y=.2, yaw=0.), STOP) and not lined_up(dict(x=13.3, y=0., yaw=.2), STOP)
    assert not lined_up(dict(x=14.6, y=0., yaw=0.), STOP)


def test_failed_leg_stale_pose_and_abort_do_not_become_ready():
    route, navigation = make(dict(x=-3.15, y=-3.6, yaw=0.))
    route.advance()
    navigation.state = 'ABORTED'
    assert route.advance() == 'failed' and 'ABORTED' in route.failure

    route, navigation = make(dict(x=-3.15, y=-3.6, yaw=0.), age=2.)
    assert route.advance() == 'leaving' and not navigation.goals
    route.pose_deadline = 0.
    assert route.advance() == 'failed'

    route, navigation = make(dict(x=-3.15, y=-3.6, yaw=0.))
    route.advance()
    route.abort('HOLD')
    assert navigation.inhibited == [('run:station-exit', 'HOLD')] and route.advance() == 'failed'

    corridor = Corridor()
    route, navigation = make(dict(x=5., y=-3., yaw=0.), corridor=corridor)
    route.advance(), route.advance()
    route.abort('HOLD')
    assert corridor.aborted == 'HOLD' and route.advance() == 'failed' and not navigation.goals
    route.close()
    assert corridor.closed


def test_exit_waits_until_the_lane_ahead_is_free():
    here, ahead = dict(x=-3.15, y=-3.6, yaw=0.), dict(x=-.2, y=-3.6, yaw=0.)
    route, navigation = make(here, others={'robot_3': ahead})
    assert route.advance() == 'leaving' and route.waiting == 'EXIT_LANE_OCCUPIED' and not navigation.goals
    ahead.update(x=12.)
    assert route.advance() == 'leaving' and len(navigation.goals) == 1


def test_line_up_point_keeps_a_robot_at_a_facing_stop_out_of_the_turning_limit():
    """In w47 AX_2 could not turn at 2.1 m, because the robot at the facing stop was 0.99 m ahead of it."""
    catalog = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    stations = {name: info['stop_poses'] for name, info in catalog['catalog']['locations'].items()
                if name.startswith('station_')}
    stops = [item for stop_poses in stations.values() for item in stop_poses.items()]
    farther = set()
    for name, stop_poses in stations.items():
        for role, stop in stop_poses.items():
            start = align_pose(stop, stops)
            assert lined_up(start, stop)
            if math.dist((start['x'], start['y']), (stop['x'], stop['y'])) > ALIGN_DISTANCE_M + .1:
                farther.add((name, role))
    assert farther == {('station_src', 'TRANSPORTER'), ('station_src_b', 'TRANSPORTER')}


def test_partners_that_move_within_one_warehouse_go_one_after_the_other():
    """The poses of w31, where both robots started together and AX_2 stopped for a collision ahead."""
    first, second = dict(x=-.5, y=-3.65, yaw=math.pi / 2), dict(x=.77, y=-3.65, yaw=math.pi / 2)
    near, far = (dict(x=x, y=-2.95, yaw=-math.pi / 2) for x in (-1.88, -3.15))

    route, navigation = make(first, target=near, others={'robot_2': second})
    assert [route.advance() for _ in range(2)] == ['routing', 'aligning'] and len(navigation.goals) == 1

    route, navigation = make(second, target=far, others={'robot_2': first})
    route.stops = [('TRANSPORTER', near)]
    for x, y in ((-.5, -3.65), (-1.2, -2.), (-1.88, -.85)):
        first.update(x=x, y=y)
        assert route.advance() in ('leaving', 'routing') and not navigation.goals
    assert route.waiting == 'ALIGN_PATH_OCCUPIED'
    first.update(near)
    assert route.advance() == 'aligning' and len(navigation.goals) == 1


def test_the_next_robot_leaves_only_when_the_previous_one_is_inside_the_corridor():
    entrances = {}
    options = dict(side=lambda x: 'west' if x < 2.6 else 'east', entrances=entrances)
    corridor = Corridor()
    first, _ = make(dict(x=-3.15, y=-3.6, yaw=0.), corridor=corridor, **options)
    second, navigation = make(dict(x=-3.15, y=-3.6, yaw=0.), corridor=Corridor(), **options)
    second.navigation.robot = 'robot_2'
    first.advance()
    second._pose = first._pose
    assert second.advance() == 'leaving' and second.waiting == 'ENTRANCE_OCCUPIED' and not navigation.goals
    first.navigation.state, first.navigation.stopped = 'ARRIVED', True
    first.advance(), first.advance()
    assert entrances == {'west': 'robot_1'}
    corridor.entered = True
    first.advance()
    second.advance()
    assert entrances == {'west': 'robot_2'} and len(navigation.goals) == 1
    same_side, navigation = make(dict(x=-3.15, y=-3.6, yaw=0.), target=dict(x=.77, y=-2.6, yaw=0.), **options)
    same_side.advance()
    assert len(navigation.goals) == 1 and entrances == {'west': 'robot_2'}


def test_goes_round_the_shelf_when_the_partner_is_already_docked():
    """In w60 AX_1 turned into the slot between the docked AX_2 and the shelf and could not turn there."""
    catalog = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    stops = {name: info['stop_poses'] for name, info in catalog['catalog']['locations'].items()
             if name.startswith('station_')}
    every = [item for pair in stops.values() for item in pair.items()]
    target, partner = stops['station_src_b']['MANIPULATOR'], stops['station_src_b']['TRANSPORTER']
    corridor_exit = dict(x=.52, y=-5.02, yaw=math.pi)

    route, navigation = make(corridor_exit, target=target, others={'robot_4': partner})
    route.stops = every
    assert [route.advance() for _ in range(2)] == ['routing', 'aligning']
    around, = navigation.goals
    assert around['execution_id'] == 'run:station-round' and around['precise_stop'] is False
    assert (around['x'], around['y']) == (pytest.approx(-5.75), pytest.approx(-1.90))
    assert route.advance() == 'aligning' and len(navigation.goals) == 1
    navigation.state, navigation.stopped = 'ARRIVED', True
    assert route.advance() == 'aligning' and navigation.goals[-1]['execution_id'] == 'run:station-align'
    assert route.advance() == 'aligning'
    navigation.state, navigation.stopped = 'ARRIVED', True
    assert route.advance() == 'ready' and len(navigation.goals) == 2

    # Without a docked partner, or coming from behind the stop, the direct way stays.
    for start, name, role, other in (
            (corridor_exit, 'station_src_b', 'MANIPULATOR', dict(x=17.5, y=-1.73, yaw=0.)),
            (corridor_exit, 'station_src', 'MANIPULATOR', stops['station_src']['TRANSPORTER']),
            (dict(x=13.1, y=0., yaw=0.), 'station_dst', 'MANIPULATOR', stops['station_dst']['TRANSPORTER']),
            (dict(x=13.1, y=0., yaw=0.), 'station_dst_b', 'MANIPULATOR', stops['station_dst_b']['TRANSPORTER'])):
        route, navigation = make(start, target=stops[name][role], others={'robot_4': other})
        route.stops = every
        route.advance(), route.advance()
        assert [goal['execution_id'] for goal in navigation.goals] == ['run:station-align']
