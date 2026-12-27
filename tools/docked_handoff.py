"""Plan one handoff's arm motions from the poses at which both robots actually stopped (Gazebo only)."""

import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from arm_geometry import ARM_JOINTS, ArmGeometry
from plan_gazebo_arm_path import SceneBoxes, box, screen_scene_path

TRAVEL = [.526120, .825143, -.101008, -.724135, 0.0]
# The upper arm touches its mount on the shelf side unless the shoulder is nearly upright (within .35 rad).
SHELF_SEED = [-2.75, -.1, .3, -.2]
# Shelf (box centre) relative to AX_1: beside the body, away from AX_2.
SHELF_LOCAL_XY_M = (.05, -.74)
BOX_CENTER_HEIGHT_M = 1.30
SHELF_WIDTH_M = .18
# Peak values of each rest-to-rest cubic, below config/arm_joint_limits.yaml.
PEAK_SPEED = np.array([.30, .42, .42, .60, .60])
PEAK_ACCELERATION = np.array([.42, .42, .60, .85, .85])
RELEASE_GAP_M = .035
# The whole box, at any heading, stays inside the 0.34 m cargo bounds.
CARGO_REACH_M = .23


class DockedHandoff:
    """Joint paths of one stop; base, peer and points are Gazebo world (position, Rotation) values."""

    def __init__(self, base, peer, cargo_offset, box_size, box_below_tcp, shelf=None):
        self.arm = ArmGeometry()
        self.base, self.peer = base, peer
        self.size, self.below = box_size, box_below_tcp
        self.lower, self.upper = (np.array(v)[:4] for v in zip(*(self.arm.limits[n] for n in ARM_JOINTS)))
        self.normal = self.tcp(TRAVEL)[:3, 2]
        self.cargo_offset = np.asarray(cargo_offset, float)
        # Put the box beside AX_1 even when the two robots stopped with a fore-aft offset.
        beside = np.clip(self.deck_frame(base[0])[0], -.17, .17)
        self.cargo_local = np.array([beside, -.22, box_size / 2 + box_below_tcp + .002])
        solids = {}
        for name, shape in ArmGeometry(robot_model='AX_2').obstacle_shapes([]).items():
            solids[name] = self._solid(peer[0] + peer[1].apply(shape['position']),
                                       peer[1] * Rotation.from_quat(shape['orientation']), shape['size_xyz_m'])
        if shelf is not None:
            solids['shelf'] = self._solid(shelf[0], Rotation.identity(), shelf[1])
        self.obstacles = SceneBoxes([(name, box(solid), False) for name, solid in solids.items()])
        self.screening = []

    def tcp(self, joints):
        return self.arm.frames(joints)['epick_tcp']

    def _solid(self, position, rotation, size):
        inverse = self.base[1].inv()
        return {'position': inverse.apply(np.asarray(position, float) - self.base[0]).tolist(),
                'orientation': (inverse * rotation).as_quat().tolist(), 'size_xyz_m': list(map(float, size))}

    def local(self, world):
        return self.base[1].inv().apply(np.asarray(world, float) - self.base[0])

    def solve(self, goal, seed):
        def error(joints):
            frame = self.tcp([*joints, 0.])
            return np.r_[frame[:3, 3] - goal, frame[:3, 2] - self.normal]

        result = least_squares(error, np.clip(seed, self.lower, self.upper),
                               bounds=(self.lower, self.upper), max_nfev=130)
        if np.linalg.norm(result.fun) > .003:
            raise ValueError(f'No arm pose reaches {np.round(goal, 3).tolist()}')
        return result.x.tolist() + [0.]

    def path(self, start, goals, carrying):
        """Screen every joint segment against both robots and the shelf before it can be used."""
        half = self.size / 2
        payload = ((np.array([0., 0., self.below]), np.eye(3), np.full(3, half - .003)) if carrying else None)
        previous = start
        for index, goal in enumerate(goals):
            result = screen_scene_path(self.arm, np.array(previous), np.array(goal), self.obstacles, payload)
            self.screening.append(result)
            if not result['allowed']:
                raise ValueError(f'Arm segment {index} rejected: {result}')
            previous = goal
        return goals

    def deck_route(self, tcp_on_deck):
        """Enter over the rail, then descend; tcp_on_deck is in the cargo frame."""
        tip = np.array(tcp_on_deck, float)
        lift = tip[2] - self.cargo_local[2]
        target = self.local(self.peer[0] + self.peer[1].apply(self.cargo_offset + tip)) - [0, 0, lift]
        deck = self.solve(target + [0, 0, lift], [.39, -1.12, .84, .28])
        high = target[2] + .58
        outside = self.solve([target[0], .49, high], [.77, .4, -.12, -.3])
        above = self.solve([target[0], target[1], high], [.39, -.48, .77, -.28])
        halfway = self.solve(target + [0, 0, .29], [.39, -.8, .72, .08])
        return outside, above, halfway, deck

    def deck_frame(self, world):
        return self.peer[1].inv().apply(np.asarray(world, float) - self.peer[0]) - self.cargo_offset

    def _motion(self, target, start, approach, retreat, carrying):
        self.path(start, approach, carrying)
        self.path(approach[-1], retreat, not carrying)
        return dict(target=np.asarray(target, float).tolist(), start=start, approach=approach, retreat=retreat)

    def load(self, box_center):
        """PICK from the shelf and PLACE on the cargo deck; the last retreat ends clear of the deck rails."""
        pick = np.asarray(box_center, float) + [0, 0, self.below]
        contact = self.solve(self.local(pick), SHELF_SEED)
        lifted = self.solve(self.local(pick) + [0, 0, .12], contact[:4])
        raised = [TRAVEL[0], *lifted[1:]]
        outside, above, halfway, release = self.deck_route(self.cargo_local + [0, 0, RELEASE_GAP_M])
        moves = (self._motion(pick, TRAVEL, [raised, lifted, contact], [lifted], False),
                 self._motion(self.cargo_local + [0, 0, RELEASE_GAP_M], lifted,
                              [raised, outside, above, halfway, release], [halfway, above, outside], True))
        self.path(outside, [TRAVEL], False)
        return moves

    def unload(self, deck_center, box_center):
        """PICK the box where it now stands on the deck and PLACE it at box_center on the shelf."""
        on_deck = self.deck_frame(deck_center)
        if np.any(np.abs(on_deck[:2]) > CARGO_REACH_M + .02) or abs(on_deck[2] - self.size / 2) > .03:
            raise ValueError(f'The box is not where it can be picked on the cargo deck: {np.round(on_deck, 3).tolist()}')
        pick = on_deck + [0, 0, self.below + .010]
        put = np.asarray(box_center, float) + [0, 0, self.below + RELEASE_GAP_M]
        outside, above, halfway, contact = self.deck_route(pick)
        release = self.solve(self.local(put), SHELF_SEED)
        lifted = self.solve(self.local(put) + [0, 0, .085], release[:4])
        raised = [TRAVEL[0], *lifted[1:]]
        moves = (self._motion(pick, TRAVEL, [outside, above, halfway, contact], [halfway], False),
                 self._motion(put, halfway, [above, outside, raised, lifted, release], [lifted, raised], True))
        self.path(raised, [TRAVEL], False)
        return moves


def timed_points(start, goals):
    """Rest-to-rest cubic segments within the joint limits."""
    elapsed, previous = 250, list(start)
    points = [dict(time_ms=elapsed, positions=previous, velocities=[0.] * 5)]
    for goal in goals:
        change = np.abs(np.array(goal) - previous)
        elapsed += int(1000 * max(.8, np.max(1.5 * change / PEAK_SPEED),
                                  np.max(np.sqrt(6 * change / PEAK_ACCELERATION)))) + 1
        points.append(dict(time_ms=elapsed, positions=list(goal), velocities=[0.] * 5))
        previous = goal
    points.append(dict(time_ms=elapsed + 1000, positions=list(previous), velocities=[0.] * 5))
    return points


def handoff_entries(request):
    """Build the C4 catalog entries and the A3 input of one step from a JSON request."""
    def pose(name):
        return np.array(request[name]['position'], float), Rotation.from_quat(request[name]['orientation'])

    loading = request['step'] == 'load_pick_and_stow'
    if not loading and request['step'] != 'unload_place':
        raise ValueError('Only a load or an unload step can be planned')
    size, shelf = request['box_size'], np.array(request['shelf_box_center'], float)
    top = shelf[2] - size / 2 - .002
    planner = DockedHandoff(pose('base'), pose('peer'), request['cargo_offset'], size, request['box_below_tcp'],
                            shelf=([shelf[0], shelf[1], top / 2], [SHELF_WIDTH_M, SHELF_WIDTH_M, top]))
    moves = planner.load(request['box']) if loading else planner.unload(request['box'], shelf)
    cargo_frame = request['peer_anchor']['robot_id'] + '/cargo_link'
    executions, result = {}, {}
    for operation, move, on_map in zip(('PICK', 'PLACE'), moves, (loading, not loading)):
        position = np.array(move['target']) + (request['world_to_map'] if on_map else [0., 0., 0.])
        frame = 'map' if on_map else cargo_frame
        points = timed_points(move['start'], move['approach'])
        retreat = timed_points(points[-1]['positions'], move['retreat'])
        executions[request['executions'][operation]] = dict(
            object_id=request['object_id'], operation=operation, joint_names=ARM_JOINTS,
            target=dict(frame_id=frame, position=position.tolist(), orientation=[0., 0., 0., 1.]),
            start_positions=points[0]['positions'], points=points,
            post_contact=dict(start_positions=points[-1]['positions'], points=retreat),
            base_anchor=request['base_anchor'], peer_anchor=request['peer_anchor'])
        result[operation.lower() + '_pose'] = {
            'header': {'frame_id': frame, 'stamp': request['stamp']},
            'pose': {'position': dict(zip('xyz', position.tolist())),
                     'orientation': dict(x=0., y=0., z=0., w=1.)}}
    return dict(executions=executions, a3_input=result, screened_segments=len(planner.screening))


if __name__ == '__main__':
    source, output = map(Path, sys.argv[1:])
    output.write_text(json.dumps(handoff_entries(json.loads(source.read_text(encoding='utf-8')))), encoding='utf-8')
