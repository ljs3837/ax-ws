"""Exercise A2's actual callbacks with controlled ROS and receipt clocks."""
from collections import deque
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/ax_control/scripts'))
import suction_tool_node as tool  # noqa: E402


class AttachClockTests(unittest.TestCase):
    def setUp(self):
        self.clock = SimpleNamespace(nanoseconds=1_000_000_000)
        self.node = SimpleNamespace(
            lock=threading.Lock(), get_clock=lambda: SimpleNamespace(now=lambda: self.clock),
            last_ros_ns=0, plugin_stamp_ns=0, plugin_samples=deque(maxlen=64),
            attached=False, object_id='', revision=0, last_published=None,
            session_id='initial', tool_id='tool', robot_id='robot_1',
            actuation_screen=SimpleNamespace(), attach_publisher=Mock())
        self.node._track_ros_clock = lambda now: tool.SuctionToolNode._track_ros_clock(self.node, now)
        self.wall = 1.
        timer = patch.object(tool, 'boottime_seconds', side_effect=lambda: self.wall)
        timer.start()
        self.addCleanup(timer.stop)

    def receive(self, ms, state='1 box'):
        tool.SuctionToolNode.on_plugin_state(
            self.node, SimpleNamespace(data=f'{state} ok {ms * 1_000_000}'))

    def publish(self):
        tool.SuctionToolNode.publish_attach_state(self.node)
        return self.node.attach_publisher.publish.call_args.args[0]

    def test_pending_refresh_does_not_extend_or_invalidate_same_state(self):
        self.receive(1000)
        initial = self.publish()
        self.assertTrue(initial.meta.valid)
        self.wall += .2
        self.receive(1010)
        self.assertEqual(self.publish(), initial)
        self.wall += .11
        self.assertFalse(self.publish().meta.valid)
        self.clock.nanoseconds += 10_000_000
        self.assertTrue(self.publish().meta.valid)

    def test_release_and_reattach_invalidate_previous_proof(self):
        self.receive(1000)
        self.receive(1010, '0 -')
        self.assertFalse(self.publish().meta.valid)
        self.receive(1020)
        self.assertFalse(self.publish().meta.valid)
        self.clock.nanoseconds += 20_000_000
        self.assertTrue(self.publish().meta.valid)
        self.receive(1030, '1 other')
        self.assertFalse(self.publish().meta.valid)

    def test_sim_expiry_and_rewind(self):
        self.receive(1000)
        self.clock.nanoseconds += 310_000_000
        self.assertFalse(self.publish().meta.valid)
        self.clock.nanoseconds = 1_000_000_000
        self.assertFalse(self.publish().meta.valid)
        self.assertNotEqual(self.node.session_id, 'initial')
