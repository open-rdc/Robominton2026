import numpy as np
import pytest
from robom1_mono_chase.ballistics import thrown_ball


def test_throw_initial_apex_and_landing():
    origin, velocity = np.array([3., .6, 1.]), np.array([-.6, -.05, 1.5])
    position, landed, duration = thrown_ball(origin, velocity, 0.)
    np.testing.assert_allclose(position, origin)
    assert not landed and .6 < duration < .7
    apex, _, _ = thrown_ball(origin, velocity, velocity[2]/9.81)
    assert apex[2] > origin[2]
    final, landed, _ = thrown_ball(origin, velocity, duration)
    assert landed and final[2] == .025
    np.testing.assert_allclose(final[:2], origin[:2]+velocity[:2]*duration)
    later, _, _ = thrown_ball(origin, velocity, duration+10)
    np.testing.assert_allclose(later, final)


def test_waiting_and_invalid_throw():
    position, landed, _ = thrown_ball([3., 0., 1.], [-1., 0., 1.], -1.)
    np.testing.assert_allclose(position, [3., 0., 1.])
    assert not landed
    with pytest.raises(ValueError):
        thrown_ball([0., 0., -.1], [0., 0., 1.], 0.)


def test_slow_motion_preserves_path_and_extends_flight():
    origin, velocity = [3., .6, 1.], [-.6, -.05, 1.5]
    for t in [0., .1, .3, .62, .8]:
        normal, landed, duration = thrown_ball(origin, velocity, t)
        slow, slow_landed, slow_duration = thrown_ball(origin, velocity, t/.15, time_scale=.15)
        np.testing.assert_allclose(slow, normal)
        assert slow_landed == landed
        assert abs(slow_duration-duration/.15) < 1e-10
    for scale in [0., -1., 1.1, float('nan')]:
        with pytest.raises(ValueError):
            thrown_ball(origin, velocity, 0., time_scale=scale)
