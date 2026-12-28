"""Check lane selection against the Gazebo B3 and D3 configuration."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in (
    'src/ax_fleet_manager', 'src/ax_corridor_manager', 'src/ax_environment', 'tools',
)]

from ax_fleet_manager.corridor_routing import CorridorRouter  # noqa: E402
from ax_fleet_manager.inventory import parse_catalog  # noqa: E402
from ax_fleet_manager.ports import PortError  # noqa: E402
from generate_b3_regions import write_gazebo_bundle  # noqa: E402


@pytest.fixture
def router(tmp_path):
    regions, policy = write_gazebo_bundle(tmp_path, traffic_plan=True)
    node = SimpleNamespace(get_parameter=lambda _: SimpleNamespace(value=True))
    with patch('ax_fleet_manager.corridor_routing.Buffer'), patch(
        'ax_fleet_manager.corridor_routing.TransformListener',
    ):
        return CorridorRouter(node, regions, policy, '/ax/dev/d2_live/fleet_tasks', 3)


def test_select_lanes_from_travel_direction_or_emergency_destination(router):
    assert router.select(-2.0, 15.0, 'station_dst') == ('corridor_2', 'west')
    assert router.select(15.0, -2.0, 'station_src') == ('corridor_1', 'east')
    assert router.select(-2.0, 24.8, 'charging_station_destination') == ('corridor_3', 'west')
    assert router.select(15.0, -1.0, 'recovery_wait_src') == ('corridor_3', 'east')
    assert router.select(16.0, 24.8, 'charging_station_destination') is None
    with pytest.raises(PortError, match='D3_ROUTE_SIDE_UNAVAILABLE'):
        router.select(5.0, 15.0, 'station_dst')


def test_emergency_destinations_are_registered_in_the_development_catalog(router):
    fixture = ROOT / 'src/ax_fleet_manager/config/dev_live.json'
    catalog = parse_catalog(json.loads(fixture.read_text(encoding='utf-8'))['catalog'])
    zones = {item['id']: item['bounds'] for item in router.regions['regions']
             if item['kind'] in ('waiting', 'workstation')}
    for location_id in router.emergency_destinations:
        entry = catalog.get(location_id)
        assert entry['active'] and entry['zone_id'] == location_id
        if entry['purpose'] == 'WAIT':
            west, south, east, north = zones[location_id]
            for pose in entry['stop_poses'].values():
                assert west < pose['x'] < east and south < pose['y'] < north
    for location_id in ('station_src', 'station_dst'):
        station = catalog.get(location_id)
        other = catalog.get(location_id + '_b')
        west, south, east, north = zones[location_id]
        for role, pose in station['stop_poses'].items():
            assert west < pose['x'] < east and south < pose['y'] < north
            second = other['stop_poses'][role]
            assert math.dist((second['x'], second['y']), (pose['x'], pose['y'])) >= 1.4
            assert west < second['x'] < east and south < second['y'] < north
    assert [catalog.get(name)['location_revision'] for name in (
        'station_src', 'station_src_b', 'station_dst', 'station_dst_b')] == [4, 3, 3, 4]
    for name in ('station_src', 'station_src_b', 'station_dst', 'station_dst_b'):
        # AX_1 stands between its shelf and AX_2 within arm reach, with room for either robot to turn.
        station = catalog.get(name)
        arm, carrier = station['stop_poses']['MANIPULATOR'], station['stop_poses']['TRANSPORTER']
        c, s = math.cos(arm['yaw']), math.sin(arm['yaw'])
        assert carrier['yaw'] == arm['yaw']
        for point, ahead, left in ((carrier, 0., 1.27), (station['pose'], .05, -.74)):
            dx, dy = point['x'] - arm['x'], point['y'] - arm['y']
            assert (dx * c + dy * s, dy * c - dx * s) == (pytest.approx(ahead), pytest.approx(left))
    assert catalog.get('charging_station_source')['pose']['x'] == -8.2
    assert catalog.get('charging_station_destination')['pose']['x'] == 24.8
    for location_id in ('charging_station_source', 'charging_station_destination'):
        entry = catalog.get(location_id)
        assert entry['pose']['yaw'] == -math.pi / 2
        for pose in entry['stop_poses'].values():
            assert pose['x'] == entry['pose']['x'] and pose['y'] > entry['pose']['y']
            assert pose['yaw'] == -math.pi / 2
            # The complete Nav2 0.10 m goal tolerance stays inside the 0.45 m pad.
            assert math.dist((pose['x'], pose['y']), (entry['pose']['x'], entry['pose']['y'])) + .10 < .45


@pytest.mark.parametrize('yaw, staged', ((1.2, False), (.1, True), (None, False)))
def test_approach_ends_early_only_when_the_robot_faces_the_corridor(yaw, staged):
    from types import SimpleNamespace

    from ax_fleet_manager import corridor_routing

    canceled = []
    navigation = SimpleNamespace(
        robot='robot_1', get_execution=lambda _: dict(state='ACTIVE'), cancel=canceled.append)
    route = object.__new__(corridor_routing.RoutePreparation)
    route.navigation, route.buffer, route.approach_id = navigation, None, 'run:d3-approach'
    route.clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1))
    route.crossing = SimpleNamespace(approach_observed=lambda: True, TERMINAL_NAV=('ARRIVED', 'CANCELED'))
    route.approach, route.approach_sent = dict(yaw=0.), True
    route.interrupted, route.staging_stop, route.failure, route.phase = False, False, '', 'approaching'
    transform = None if yaw is None else SimpleNamespace(
        rotation=SimpleNamespace(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
    with patch.object(corridor_routing, 'recent_robot_transform', return_value=transform):
        route._advance_approach()
    assert canceled == (['run:d3-approach'] if staged else []) and route.staging_stop is staged

def test_the_robot_turns_toward_the_corridor_outside_its_approach_zone(router):
    from ax_environment.regions import observe_robot
    from ax_fleet_manager import corridor_routing

    outline, sent, rows = [-.78, -.42, .82, .613364], [], {}

    def submit(**goal):
        sent.append(goal)
        rows[goal['execution_id']] = dict(state='ACTIVE')

    navigation = SimpleNamespace(robot='robot_1', submit=submit, get_execution=rows.get,
                                 recovery_status=lambda _: dict(stopped_after_terminal=True))
    crossing = SimpleNamespace(execution_id='run:d3-crossing', approach_observed=lambda: False,
                               TERMINAL_NAV=('ARRIVED', 'ABORTED', 'CANCELED'))
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)))
    execution = dict(execution_id='run', assignment_id='a', assignment_generation=1)
    turned = SimpleNamespace(translation=SimpleNamespace(x=.77, y=-.85),
                             rotation=SimpleNamespace(x=0., y=0., z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)))
    for corridor, side in (('corridor_2', 'west'), ('corridor_1', 'east')):
        sent.clear()
        rows.clear()
        with patch.object(corridor_routing, 'CorridorCrossing', return_value=crossing), patch.object(
                corridor_routing, 'recent_robot_transform', return_value=turned):
            route = corridor_routing.RoutePreparation(
                node, navigation, router.regions, router.bounds[corridor], corridor, side, execution, None)
            route.advance()
            route.advance()
            assert [goal['execution_id'] for goal in sent] == ['run:d3-line-up']
            rows['run:d3-line-up']['state'] = 'ARRIVED'
            route.advance()
        assert [goal['execution_id'] for goal in sent] == ['run:d3-line-up', 'run:d3-approach']
        # Every heading, 0.15 m off the goal in any direction, stays outside every approach zone.
        goal = sent[0]
        for step in range(72):
            yaw = step * math.pi / 36
            for dx, dy in ((.15, 0), (-.15, 0), (0, .15), (0, -.15)):
                seen = observe_robot(router.regions, outline, (goal['x'] + dx, goal['y'] + dy, yaw), frame_id='map',
                                     map_revision=3, position_valid=True, outline_complete=True, age_s=0.,
                                     uncertainty_m=.05)
                assert {row.state for row in seen.values()} == {'OUTSIDE'}

def test_a_stop_beside_the_exit_is_lined_up_before_the_corridor_is_released(router):
    from types import SimpleNamespace as Row

    from ax_corridor_manager import crossing as d3
    from ax_fleet_manager import corridor_routing
    from ax_fleet_manager.station_docking import align_pose
    from ax_interfaces.msg import CorridorObservation as Seen

    fixture = json.loads((ROOT / 'src/ax_fleet_manager/config/dev_live.json').read_text(encoding='utf-8'))
    stops = parse_catalog(fixture['catalog']).get('station_src')['stop_poses']
    execution = dict(execution_id='run', assignment_id='a', assignment_generation=1)
    settled = {}
    for role, stop in stops.items():
        with patch.object(corridor_routing, 'CorridorCrossing') as made:
            corridor_routing.RoutePreparation(Row(get_clock=lambda: None), Row(robot='robot_1'), router.regions,
                                              router.bounds['corridor_1'], 'corridor_1', 'east', execution, None,
                                              align_pose(stop))
        settled[role] = made.call_args.kwargs['settle']
    # Both stand in the way of the next robot's exit goal while they turn (w56).
    assert all(settled[role][0] == 'run:d3-settle' for role in ('TRANSPORTER', 'MANIPULATOR'))
    for stop in parse_catalog(fixture['catalog']).get('station_src_b')['stop_poses'].values():
        with patch.object(corridor_routing, 'CorridorCrossing') as made:
            corridor_routing.RoutePreparation(Row(get_clock=lambda: None), Row(robot='robot_1'), router.regions,
                                              router.bounds['corridor_1'], 'corridor_1', 'east', execution, None,
                                              align_pose(stop))
        assert made.call_args.kwargs['settle'] is None

    sent, rows, stopped = [], {'run:d3-crossing': dict(state='ARRIVED')}, dict(stopped_after_terminal=False)
    leg = object.__new__(d3.CorridorCrossing)
    leg.phase, leg.entered, leg.failure, leg.settle = 'driving', True, '', settled['MANIPULATOR']
    leg.execution_id, leg.assignment_id, leg.assignment_generation = 'run:d3-crossing', 'a', 1
    leg.navigation = Row(get_execution=rows.get, submit=lambda **goal: sent.append(goal),
                         recovery_status=lambda _: stopped)
    leg._owns = lambda states: True
    leg._drive(Seen.OUTSIDE)
    assert not sent and leg.phase == 'driving'
    stopped['stopped_after_terminal'] = True
    leg._drive(Seen.OUTSIDE)
    assert [goal['execution_id'] for goal in sent] == ['run:d3-settle'] and leg.phase == 'driving'
    rows['run:d3-settle'] = dict(state='ACTIVE')
    leg._drive(Seen.APPROACHING)
    assert leg.phase == 'driving'
    rows['run:d3-settle']['state'] = 'ARRIVED'
    leg._drive(Seen.OUTSIDE)
    assert leg.phase == 'exit' and leg.execution_id == 'run:d3-settle'
    canceled = []
    rows['run:d3-settle']['state'], leg.navigation.cancel = 'ACTIVE', canceled.append
    leg.phase, leg._owns = 'driving', lambda states: False
    leg._drive(Seen.APPROACHING)
    assert leg.phase == 'stopping' and canceled == ['run:d3-settle']
