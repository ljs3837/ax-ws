"""Check both physical transport fixtures before starting Gazebo."""
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_team_transport as team
from ax_fleet_manager.live_node import load_live_file


def test_distinct_pair_inputs_and_shared_catalog(tmp_path):
    initial = {**team.INITIAL, **team.EXTRA_INITIAL}
    reports = [{}, {}]
    batches = []
    with patch.object(team, 'spawn_box') as spawn:
        for index, pair in enumerate(team.PAIRS):
            poses = [(np.array(initial[r]), Rotation.identity()) for r in pair]
            stops = [(p[0] + team.WORLD_MAP_X, p[1], 0.) for p, _ in poses]
            batches.append(team.prepare_inputs(
                tmp_path / str(index), *poses, (-.007, -.003, .254), stops,
                reports[index], pair_index=index))
    assert len({call.args[0] for call in spawn.call_args_list}) == 6
    files = team.merge_inputs(tmp_path, batches)
    arms, paths, inputs, boxes, fixture, placement = [json.loads(p.read_text()) for p in files]
    load_live_file(files[4], list(initial))
    assert set(arms) == {'robot_1', 'robot_3'}
    assert set(boxes) == set(team.BOXES)
    assert len(inputs) == 4
    assert len(paths['executions']) == 8
    assert len(placement['locations']) == 2
    for i, task in enumerate(fixture['tasks']):
        assignment = fixture['assignments'][task['task_id']]
        manipulator, carrier = team.PAIRS[i]
        assert assignment['manipulator_robot_id'] == manipulator
        assert assignment['transporter_robot_id'] == carrier
        assert task['object_id'] == team.BOXES[i]
        assert task['destination_location_id'] in placement['locations']
        for child in reports[i]['c4_execution_ids']:
            trajectory = paths['executions'][child]
            assert trajectory['object_id'] == task['object_id']
            assert trajectory['target']['frame_id'] in ('map', carrier + '/cargo_link')
