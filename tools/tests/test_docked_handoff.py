"""Arm inputs planned after docking: planner geometry and the D2 gate that waits for them."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'tools/tests')]

from ax_c4.trajectory_catalog import TrajectoryCatalog
from ax_fleet_manager import group_model as gm
from ax_fleet_manager.group_machine import apply_event
from docked_handoff import BOX_CENTER_HEIGHT_M, SHELF_LOCAL_XY_M, DockedHandoff, handoff_entries
from test_d2_group_machine import Flow, run_until


def request(step, seed):
    rng = np.random.default_rng(seed)

    def docked(x, y, z):
        return dict(position=[x + rng.uniform(-.08, .08), y + rng.uniform(-.06, .06), z],
                    orientation=Rotation.from_euler('z', rng.uniform(-.06, .06)).as_quat().tolist())

    base, peer = docked(0., 0., .389), docked(0., 1.27, .269)
    shelf = [*SHELF_LOCAL_XY_M, BOX_CENTER_HEIGHT_M]
    deck = np.array(peer['position']) + Rotation.from_quat(peer['orientation']).apply([.01, -.19, .316])
    loading = step == 'load_pick_and_stow'
    return dict(step=step, base=base, peer=peer, cargo_offset=[-.007, -.003, .241], box_size=.15,
                box_below_tcp=.085, shelf_box_center=shelf, box=shelf if loading else deck.tolist(),
                object_id='box', executions=dict(PICK='pick', PLACE='place'), world_to_map=[6.8, 0., 0.],
                stamp=dict(sec=1, nanosec=0), base_anchor=dict(base, frame_id='map'),
                peer_anchor=dict(peer, frame_id='map', robot_id='robot_2'))


@pytest.mark.parametrize('step', ('load_pick_and_stow', 'unload_place'))
def test_plan_from_offset_docking_is_a_valid_c4_catalog(tmp_path, step):
    result = handoff_entries(request(step, 7))
    path = tmp_path / 'catalog.json'
    path.write_text(json.dumps(dict(approved=True, executions=result['executions'])))
    entries = TrajectoryCatalog(path).entries
    assert set(entries) == {'pick', 'place'}
    assert all(entry[-1].retreat and entry[-1].base_anchor and entry[-1].peer_anchor for entry in entries.values())
    # The second motion starts where the first one actually ended.
    first, second = result['executions']['pick'], result['executions']['place']
    assert first['post_contact']['points'][-1]['positions'] == second['start_positions']


def test_box_that_moved_on_the_deck_is_rejected():
    data = request('unload_place', 1)
    data['box'][1] -= .15
    with pytest.raises(ValueError, match='cargo deck'):
        handoff_entries(data)


def test_unreachable_docking_is_rejected():
    data = request('load_pick_and_stow', 1)
    data['peer']['position'][1] += .4
    with pytest.raises(ValueError):
        handoff_entries(data)


@pytest.mark.parametrize('step,previous,option', (
    ('load_pick_and_stow', 'src_lock', 'source_pick_ready'),
    ('unload_place', 'dst_lock', 'unload_place_ready')))
def test_locked_pair_waits_for_docked_inputs(step, previous, option):
    from ax_fleet_manager.group_events import Tick

    flow = Flow()
    original, ready = flow.apply, [False]

    def gated(event):
        decision = apply_event(flow.state, event, flow.now(), **{option: ready[0]})
        flow.state = decision.next_state
        flow.intents.extend(decision.effects)
        return decision

    flow.apply = gated
    if step == 'unload_place':
        flow.apply = original
        run_until(flow, 'dst_nav')
        flow.apply = gated
        flow.send_all()
        flow.evidence('stopped', 'stowed')
        flow.finish('dst_lock_manipulator')
        flow.finish('dst_lock_transporter')
    else:
        run_until(flow, previous)
    assert flow.state.transfer_state == gm.TRANSFER_LOCKED and not flow.intended(step)
    gated(Tick())
    assert not flow.intended(step)
    ready[0] = True
    gated(Tick())
    assert flow.intended(step)


def test_live_node_binds_only_matching_docked_inputs(tmp_path):
    pytest.importorskip('rclpy')
    from ax_fleet_manager.a3_port import A3ActionPort
    from ax_fleet_manager.live_node import LiveDevNode

    flow = Flow()
    run_until(flow, 'src_nav')
    state = flow.state
    state.task_state, state.transfer_state = gm.TASK_RUNNING, gm.TRANSFER_LOCKED
    spec, assignment = state.spec, state.assignment
    step = gm.step_by_key(spec, 'load_pick_and_stow')
    parent = gm.build_execution(spec, assignment, step)[0]['execution_id']
    children = [gm.make_execution_id(spec.root_execution_id, step.step_key, name, 0) for name in ('PICK', 'PLACE')]
    data = request('load_pick_and_stow', 0)
    data.update(object_id=spec.object_id, executions=dict(zip(('PICK', 'PLACE'), children)))
    data['peer_anchor']['robot_id'] = assignment.transporter_robot_id
    plan = handoff_entries(data)
    budgets = [dict(budget_grant_id=f'budget-{index}', kind='GRASP_ATTEMPT', granted_attempts=1,
                    time_budget_s=90., allowed_execution_ids=[child]) for index, child in enumerate(children)]
    inputs, paths = tmp_path / 'inputs.json', tmp_path / 'paths.json'
    inputs.write_text('{}')
    paths.write_text(json.dumps(dict(approved=True, executions={})))

    node = LiveDevNode.__new__(LiveDevNode)
    node.a3 = SimpleNamespace(inputs={}, complete_input=A3ActionPort.complete_input)
    node.a3_inputs_file, node.intake_trajectories_file = inputs, str(paths)
    node.intake_file_versions, node.docked_waiting = {}, {}
    node.require_intake_post_contact, node.docked_inputs, node.require_intake_surface = True, True, False

    def replace(path, value):
        os.replace(_write(path.with_suffix('.tmp'), value), path)

    def _write(path, value):
        path.write_text(json.dumps(value))
        return path

    assert not node._pick_ready(state) and node.a3.inputs == {}
    replace(inputs, {parent: dict(plan['a3_input'], budgets=budgets)})
    assert not node._pick_ready(state) and node.docked_waiting[spec.task_id] == 'MISSING_C4_TRAJECTORY'
    moved = json.loads(json.dumps(plan['executions']))
    moved[children[0]]['target']['position'][0] += .01
    replace(paths, dict(approved=True, executions=moved))
    assert not node._pick_ready(state) and node.docked_waiting[spec.task_id] == 'A3_C4_TARGET_MISMATCH'
    replace(paths, dict(approved=True, executions=plan['executions']))
    assert node._pick_ready(state) and set(node.a3.inputs) == {parent}
    state.transfer_state = gm.TRANSFER_UNKNOWN
    assert not node._pick_ready(state)


def test_planner_keeps_the_box_above_the_rail_while_turning():
    data = request('load_pick_and_stow', 0)
    pose = {name: (np.array(data[name]['position']), Rotation.from_quat(data[name]['orientation']))
            for name in ('base', 'peer')}
    planner = DockedHandoff(pose['base'], pose['peer'], data['cargo_offset'], .15, .085)
    raised = planner.load(data['box'])[1]['approach'][0]
    bottom = pose['base'][0][2] + planner.tcp(raised)[2, 3] - .085 - .075
    assert bottom > pose['peer'][0][2] + .7425 + .05
