import math

import cv2
import numpy as np

from robom1_perception.estimation import (
    FlightFilter, camera_observation, detect_white_ball, fuse_scan, transition)
from robom1_sim.geometry import project, rotation_up, rotation_z, scan_scene


# Optical +z forward, +x right, +y down, expressed in base axes.
OPTICAL = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
K = (220., 220., 160., 120.)


def image_of(point, origin, rotation):
    optical = rotation.T @ (point-origin)
    u = K[2]+K[0]*optical[0]/optical[2]
    v = K[3]+K[1]*optical[1]/optical[2]
    image = np.full((240, 320, 3), (35, 45, 25), dtype=np.uint8)
    cv2.circle(image, (int(round(float(u))), int(round(float(v)))), max(1, int(220*.035/optical[2])), (245,)*3, -1)
    return image


def test_detection_rejects_blank_and_clipped_blob():
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    assert detect_white_ball(image) is None
    cv2.circle(image, (0, 20), 3, (255,)*3, -1)
    assert detect_white_ball(image) is None
    image[:] = 0
    cv2.circle(image, (120, 80), 4, (255,)*3, -1)
    blob = detect_white_ball(image)
    np.testing.assert_allclose([blob.u, blob.v, blob.radius], [120, 80, 4])


def test_camera_bearing_and_size_prior_covariance():
    camera = np.array([.12, 0, 1.])
    point = np.array([4., -.2, 1.6])
    blob = detect_white_ball(image_of(point, camera, OPTICAL))
    direction, measurement, covariance = camera_observation(blob, K, camera, OPTICAL, .035)
    assert np.linalg.norm(np.cross(direction, point-camera)) < .02
    assert np.all(np.linalg.eigvalsh(covariance) > 0)
    error = measurement-point
    # A 1px apparent radius gives very uncertain depth: the true error must fit
    # the advertised covariance, rather than pretending to provide lidar accuracy.
    assert error @ np.linalg.solve(covariance, error) < 9.0
    assert direction @ covariance @ direction > .2


def test_fusion_uses_surface_range_and_nonzero_pose():
    angles = np.linspace(-math.pi, math.pi, 1441)
    rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
    for yaw in [0., .7, -1.1]:
        base, rotation = np.array([1., .5, 0.]), rotation_z(yaw)
        camera = base+rotation @ np.array([.12, 0, 1.])
        lidar = base+rotation @ np.array([.18, 0, .9])
        point = base+rotation @ np.array([3., -.25, 1.8])
        local = rotation.T @ (point-lidar)
        lidar_rotation = rotation @ rotation_up(math.atan2(local[2], local[0]))
        ranges = scan_scene(lidar, rays @ lidar_rotation.T, point, .035, 20.)
        blob = detect_white_ball(image_of(point, camera, rotation @ OPTICAL))
        fused = fuse_scan(blob, K, camera, rotation @ OPTICAL, lidar, lidar_rotation,
                          angles, ranges, .035, .05, 20.)
        assert fused is not None
        assert np.linalg.norm(fused-point) < .04


def test_no_fusion_when_lidar_plane_misses_or_ranges_invalid():
    camera, lidar = np.array([.12, 0, 1.]), np.array([.18, 0, .9])
    point = np.array([4., -.2, 1.8])
    blob = detect_white_ball(image_of(point, camera, OPTICAL))
    angles = np.linspace(-math.pi, math.pi, 1441)
    rays = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
    for ranges in [np.full(1441, np.inf), np.full(1441, np.nan),
                   scan_scene(lidar, rays, point, .035, 20.)]:
        assert fuse_scan(blob, K, camera, OPTICAL, lidar, np.eye(3), angles,
                         ranges, .035, .05, 20.) is None


def test_filter_position_velocity_forecast_with_noisy_measurements():
    rng = np.random.RandomState(42)
    truth = np.array([5., -.7, 1.8, -1.6, .65, 4.8])
    tracker = FlightFilter(timeout=.5)
    for index in range(11):
        if index:
            for _ in range(50):
                truth = transition(truth, .002, .12)
        measurement = truth[:3]+rng.normal(0., .015, 3)
        tracker.update(measurement, np.eye(3)*.02**2, index*.1)
    assert np.linalg.norm(tracker.state[:3]-truth[:3]) < .05
    assert np.linalg.norm(tracker.state[3:]-truth[3:]) < .35
    points, times = tracker.forecast(horizon=.2)
    future = truth.copy()
    for _ in range(100):
        future = transition(future, .002, .12)
    assert abs(times[-1]-.2) < 1e-8
    assert np.linalg.norm(points[-1]-future[:3]) < .12
    assert np.min(np.linalg.eigvalsh(tracker.covariance)) >= -1e-10


def test_loss_outlier_and_new_serve_reinitialization():
    tracker = FlightFilter()
    covariance = np.eye(3)*.02**2
    tracker.update(np.array([4., 0, 2]), covariance, 1.)
    before = tracker.state.copy()
    # Stale or duplicate measurements must not reset a valid track.
    assert tracker.update(np.array([4., 0, 2]), covariance, .9) == 'out_of_order'
    assert tracker.update(np.array([100., 0, 2]), covariance, 1.1) == 'rejected'
    assert np.linalg.norm(tracker.state[:3]-before[:3]) < .1
    assert not tracker.valid(2.)
    assert tracker.update(np.array([5., 1, 1.8]), covariance, 2.) == 'initialized'
    np.testing.assert_allclose(tracker.state[3:], 0.)


def test_grounded_target_does_not_fall_through_floor():
    tracker = FlightFilter()
    covariance = np.eye(3)*.02**2
    tracker.update(np.array([3., .2, .035]), covariance, 0.)
    tracker.predict(.4)
    np.testing.assert_allclose(tracker.state, [3., .2, .035, 0, 0, 0])
    points, times = tracker.forecast()
    assert len(points) == len(times) == 1
