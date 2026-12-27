"""K0 흡착 상태 변화 기록: 짧은 무효 구간은 이어서 비교하고 긴 공백·세션 변경은 추정하지 않는다."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from check_k0_observations import AttachmentTracker  # noqa: E402


def state(attached, valid=True, session='s1', robot='robot_1'):
    return NS(robot_id=robot, attached=attached, object_id='box' if attached else '',
              meta=NS(valid=valid, source_session_id=session, revision=1))


class AttachmentTrackerTests(unittest.TestCase):
    def events(self, *samples):
        tracker = AttachmentTracker()
        found = [tracker.observe(message, 'robot_1', now) for now, message in samples]
        return [(e['attached'], e['object_id'], e['after_invalid']) for e in found if e]

    def test_plain_transitions(self):
        self.assertEqual(self.events((0, state(False)), (1, state(True)), (2, state(True)), (3, state(False))),
                         [(True, 'box', False), (False, 'box', False)])

    def test_short_invalid_gap_keeps_the_change(self):
        self.assertEqual(self.events((0, state(False)), (.05, state(True, valid=False)), (.1, state(True))),
                         [(True, 'box', True)])

    def test_invalid_state_is_not_a_change(self):
        self.assertEqual(self.events((0, state(False)), (.05, state(True, valid=False)), (.1, state(False))), [])

    def test_long_gap_session_change_and_other_robot_are_not_inferred(self):
        self.assertEqual(self.events((0, state(False)), (.1, state(True, valid=False)), (.7, state(True))), [])
        self.assertEqual(self.events((0, state(False)), (.1, state(True, session='s2'))), [])
        self.assertEqual(self.events((0, state(False)), (.1, state(True, robot='robot_3')), (.2, state(True))), [])


if __name__ == '__main__':
    unittest.main()
