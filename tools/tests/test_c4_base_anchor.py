"""A robot that moved, or whose pose is old, must stop the arm. Early odometry alone must not."""
from types import SimpleNamespace

import pytest
from rclpy.time import Time
from tf2_ros import TransformException

from ax_c4.manipulate_object_server import ManipulateObjectServer

ANCHOR = (1., 2., 0.), (0., 0., 0., 1.)
NOW = 10_000_000_000


def at_anchor(latest_ns, x=1., at_now=True):
    def lookup(_, __, when):
        if when.nanoseconds and not at_now:
            raise TransformException('no pose at now')
        return SimpleNamespace(
            header=SimpleNamespace(stamp=Time(nanoseconds=when.nanoseconds or latest_ns).to_msg()),
            transform=SimpleNamespace(translation=SimpleNamespace(x=x, y=2.),
                                      rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))

    server = SimpleNamespace(
        base_tf=SimpleNamespace(lookup_transform=lookup), state_ttl_s=.3,
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=NOW)),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None))
    return ManipulateObjectServer._base_at_anchor(server, 'robot_1', ANCHOR)


def test_pose_ahead_of_the_clock_is_compared_at_now():
    assert at_anchor(NOW + 5_000_000)
    assert not at_anchor(NOW + 5_000_000, x=1.03)
    assert not at_anchor(NOW + 5_000_000, at_now=False)


@pytest.mark.parametrize('latest, x, valid', (
    (NOW - 100_000_000, 1.024, True), (NOW - 100_000_000, 1.026, False), (NOW - 400_000_000, 1., False)))
def test_movement_and_age_limits(latest, x, valid):
    assert at_anchor(latest, x) is valid
