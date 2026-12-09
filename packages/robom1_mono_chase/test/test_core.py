import math

import cv2
import numpy as np
import pytest

from robom1_mono_chase.core import (Ball, PositionSmoother, approach_velocity, detect_ball,
                                   limit_acceleration, locate_ball)

K = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])


@pytest.mark.parametrize('mono', [False, True])
def test_detect_circle_and_range(mono):
    image = np.zeros((480, 640, 3), np.uint8)
    cv2.circle(image, (380, 220), 10, (245,)*3, -1)
    if mono:
        image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    ball = detect_ball(image)
    np.testing.assert_allclose([ball.u, ball.v, ball.diameter], [380, 220, 21])
    position = locate_ball(ball, K, [], 'plumb_bob')
    np.testing.assert_allclose(position, [(380-320)/500*position[2], -.04*position[2], 25/21])


def test_dark_frame_clipped_circle_rectangle_and_small_target_are_rejected():
    image = np.zeros((480, 640), np.uint8)
    assert detect_ball(image) is None
    cv2.circle(image, (0, 100), 10, 255, -1)
    cv2.rectangle(image, (200, 100), (400, 120), 255, -1)
    cv2.circle(image, (100, 100), 1, 255, -1)
    assert detect_ball(image) is None


def test_roi_tracks_nearby_target_instead_of_larger_distractor():
    image = np.zeros((480, 640), np.uint8)
    cv2.circle(image, (110, 105), 8, 255, -1)
    cv2.circle(image, (450, 300), 30, 255, -1)
    ball = detect_ball(image, Ball(100, 100, 17))
    np.testing.assert_allclose([ball.u, ball.v], [110, 105])
    assert detect_ball(image, Ball(300, 100, 10)) is None


def test_orange_color_selection():
    image = np.zeros((480, 640, 3), np.uint8)
    cv2.circle(image, (200, 200), 10, (0, 140, 255), -1)
    assert detect_ball(image) is None
    assert detect_ball(image, color='orange') is not None


def test_metric_scale_and_off_axis_position():
    point = locate_ball(Ball(450., 200., 25.), K, [], 'plumb_bob', .05)
    np.testing.assert_allclose(point, [.26, -.08, 1.])
    np.testing.assert_allclose(locate_ball(Ball(450., 200., 25.), K, [], 'plumb_bob', .1), point*2)
    with pytest.raises(ValueError):
        locate_ball(Ball(320, 240, 10), np.zeros((3, 3)), [], 'plumb_bob')
    with pytest.raises(ValueError):
        locate_ball(Ball(320, 240, 10), K, [], 'unknown')


def test_fisheye_uses_calibration_and_produces_finite_near_axis_depth():
    point = locate_ball(Ball(320., 240., 25.), K, [0.]*4, 'equidistant')
    assert np.all(np.isfinite(point)) and abs(point[2]-1.) < .002


def test_world_smoothing_and_loss_reinitialization():
    tracker = PositionSmoother(alpha=.5, reset_after=.3)
    assert tracker.update(np.array([2., 0., 1.]), 1.)
    assert not tracker.update(np.array([100., 0., 0.]), 1.)
    tracker.update(np.array([2.2, .2, 1.]), 1.1)
    np.testing.assert_allclose(tracker.position, [2.1, .1, 1.])
    tracker.update(np.array([3., 1., 1.]), 2.)
    np.testing.assert_allclose(tracker.position, [3., 1., 1.])
    assert tracker.samples == 1


def test_omni_controller_world_to_body_speed_limit_and_stop():
    velocity, distance = approach_velocity([5., 0., 3.], [1., 0., 0.], math.pi/2)
    assert distance == 4.
    np.testing.assert_allclose(velocity, [0., -.6], atol=1e-9)
    velocity, distance = approach_velocity([1.3, 0., 5.], [1., 0., 0.], 0.)
    np.testing.assert_allclose(velocity, 0.)
    assert distance < .45  # Height is not a base translation command.
    velocity, _ = approach_velocity([1.5, .5, 1.], [0., 0., 0.], 0.)
    assert np.linalg.norm(velocity) <= .6+1e-10


def test_acceleration_limit_applies_to_vector_magnitude():
    result = limit_acceleration(np.zeros(2), [.6, .6], .6, .05)
    assert abs(np.linalg.norm(result)-.03) < 1e-9
