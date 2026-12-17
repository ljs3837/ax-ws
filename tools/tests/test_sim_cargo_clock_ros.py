"""Gazebo contact and entity histories with independent /clock delivery."""
from collections import deque
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/ax_task_executor'))
from ax_task_executor.sim_cargo_load import due_sample, record_sample  # noqa: E402


class CargoClockTests(unittest.TestCase):
    def test_pending_sample_never_renews_previous_measurement(self):
        history = deque(maxlen=8)
        record_sample(history, 100_000_000, 4., 'first', {'box'})
        record_sample(history, 100_000_000, 5., 'duplicate', {'box'})
        record_sample(history, 110_000_000, 6., 'pending', {'box'})
        self.assertEqual(due_sample(history, 105_000_000)[:3], (100_000_000, 4., 'first'))
        self.assertEqual(due_sample(history, 110_000_000)[2], 'pending')
        record_sample(history, 200_000_000, 7., 'too far ahead', {'box'})
        self.assertIsNone(due_sample(history, 110_000_000))

    def test_contact_loss_and_entity_change_break_history(self):
        for changed in (set(), {'other'}):
            history = deque(maxlen=8)
            record_sample(history, 100, 4., 'present', {'box'})
            record_sample(history, 110, 5., 'changed', changed)
            self.assertIsNone(due_sample(history, 105))
            record_sample(history, 120, 6., 'present again', {'box'})
            self.assertIsNone(due_sample(history, 115))

    def test_rewind_discards_pre_reset_evidence(self):
        history = deque(maxlen=8)
        record_sample(history, 100, 4., 'old', {'box'})
        record_sample(history, 10, 5., 'new', {'box'})
        self.assertEqual(len(history), 1)
        self.assertEqual(due_sample(history, 100)[2], 'new')
