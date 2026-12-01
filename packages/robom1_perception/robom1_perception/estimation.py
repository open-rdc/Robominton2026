"""Sensor-only geometry and an EKF; no access to simulator shuttle truth.

Camera +z is optical forward. Positions/velocities are in odom, metres/seconds.
Known sphere radius is a deliberately simplified shuttle-size prior.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from robom1_sim.physics import flight_step


@dataclass
class Detection:
    u: float
    v: float
    radius: float


def detect_white_ball(image):
    """Largest compact bright connected component; NOT a trained real-shuttle detector."""
    mask = cv2.inRange(image, (200, 200, 200), (255, 255, 255))
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    del labels
    candidates = []
    for index in range(1, count):
        x, y, width, height, area = stats[index]
        if area < 3 or width < 3 or height < 3 or not 0.5 <= width / height <= 2.0:
            continue
        # A clipped blob gives a biased bearing/size: reject it.
        if x <= 0 or y <= 0 or x + width >= image.shape[1] or y + height >= image.shape[0]:
            continue
        if area / (width * height) < 0.4:
            continue
        u, v = centers[index]
        radius = (width + height - 2) / 4.0
        candidates.append((area, Detection(float(u), float(v), radius)))
    return max(candidates, key=lambda item: item[0])[1] if candidates else None


def camera_observation(detection, intrinsic, camera_origin, camera_rotation, radius):
    """Return ray, size-based fallback and uncertainty (coarse depth, better bearing)."""
    fx, fy, cx, cy = intrinsic
    optical = np.array([(detection.u-cx)/fx, (detection.v-cy)/fy, 1.0])
    direction = camera_rotation @ optical
    direction /= np.linalg.norm(direction)
    # Synthetic renderer rounds the projected radius DOWN to an integer.
    # Half a pixel also avoids assuming perfect apparent-size measurements.
    depth = min(fx, fy) * radius / (detection.radius + 0.5)
    position = camera_origin + camera_rotation @ (depth * optical)
    depth_sigma = max(0.25, 0.35 * depth)
    lateral_sigma = max(0.015, depth * 1.5 / min(fx, fy))
    covariance = (lateral_sigma**2 * np.eye(3)
                  + (depth_sigma**2-lateral_sigma**2) * np.outer(direction, direction))
    return direction, position, covariance


def fuse_scan(detection, intrinsic, camera_origin, camera_rotation,
              lidar_origin, lidar_rotation, angles, ranges, radius, range_min, range_max):
    """Associate compact foreground returns to the image blob and recover its centre.

    First-return LiDAR measures the surface, not the centre. Intersect the camera
    centre ray with a radius-sized sphere around each return and take the rear
    solution. Image-size and compactness gates reject most wall/floor returns.
    This is a single-object heuristic, not a clutter-proof data association method.
    """
    fx, fy, cx, cy = intrinsic
    direction, _, _ = camera_observation(
        detection, intrinsic, camera_origin, camera_rotation, radius)
    ranges = np.asarray(ranges)
    angles = np.asarray(angles)
    finite_ranges = np.where(np.isfinite(ranges), ranges, -1.0)
    valid = (finite_ranges >= range_min) & (finite_ranges <= range_max)
    ids = np.flatnonzero(valid)
    if not len(ids):
        return None
    rays = np.column_stack((np.cos(angles[ids]), np.sin(angles[ids]), np.zeros(len(ids))))
    points = lidar_origin + (rays * ranges[ids, None]) @ lidar_rotation.T
    optical = (points-camera_origin) @ camera_rotation
    forward = optical[:, 2]
    safe = np.maximum(forward, 1e-6)
    pixels = np.column_stack((cx+fx*optical[:, 0]/safe, cy+fy*optical[:, 1]/safe))
    pixel_gate = detection.radius + 1.5
    in_blob = np.linalg.norm(pixels-[detection.u, detection.v], axis=1) <= pixel_gate
    # Include pixel quantization, but do not accept arbitrarily far background.
    low_depth = min(fx, fy)*radius/(detection.radius+1.5)
    high_depth = min(fx, fy)*radius/max(0.5, detection.radius-0.5)
    keep = ((forward > 0) & in_blob & (forward > low_depth-2*radius)
            & (forward < high_depth+2*radius))
    points, ids = points[keep], ids[keep]
    if not len(ids):
        return None
    groups, group = [], [0]
    for index in range(1, len(ids)):
        if ids[index]-ids[index-1] > 1 or np.linalg.norm(points[index]-points[index-1]) > 3*radius:
            groups.append(group)
            group = []
        group.append(index)
    groups.append(group)
    candidates = []
    for group in groups:
        cluster = points[group]
        if np.linalg.norm(np.ptp(cluster, axis=0)) > 4*radius:
            continue
        delta = cluster-camera_origin
        along = delta @ direction
        perpendicular_sq = np.sum(delta*delta, axis=1)-along*along
        # Bearing uncertainty of about one image pixel can displace the ray.
        tolerance = max(radius, np.median(along)/min(fx, fy))
        good = perpendicular_sq <= tolerance*tolerance
        if not np.any(good):
            continue
        centres = along[good] + np.sqrt(np.maximum(0.0, radius*radius-perpendicular_sq[good]))
        centre = camera_origin + float(np.median(centres))*direction
        candidates.append(centre)
    if not candidates:
        return None
    # Foreground preference within a deliberately limited size/bearing gate.
    return min(candidates, key=lambda point: np.linalg.norm(point-camera_origin))


def transition(state, dt, drag):
    position, velocity = flight_step(state[:3], state[3:], dt, drag)
    return np.r_[position, velocity]


class FlightFilter:
    """Six-state EKF, gravity + quadratic drag, bounded coasting after missing data."""
    def __init__(self, drag=0.12, timeout=0.5, acceleration_noise=4.0, floor=0.035):
        self.drag, self.timeout, self.noise = drag, timeout, acceleration_noise
        self.floor = floor
        self.state = self.covariance = self.time = self.observed_at = None
        self.count = 0

    def valid(self, stamp):
        return self.state is not None and 0 <= stamp-self.observed_at <= self.timeout

    def reset(self, position, covariance, stamp):
        self.state = np.r_[position, np.zeros(3)]
        self.covariance = np.zeros((6, 6))
        self.covariance[:3, :3] = covariance
        self.covariance[3:, 3:] = np.eye(3)*25.0
        self.time = self.observed_at = stamp
        self.count = 1

    def predict(self, stamp):
        if self.state is None or stamp < self.time:
            return False
        dt = stamp-self.time
        steps = max(1, math.ceil(dt/0.02))
        h = dt/steps
        for _ in range(steps):
            speed = np.linalg.norm(self.state[3:])
            jacobian = np.zeros((6, 6))
            jacobian[:3, 3:] = np.eye(3)
            if speed > 1e-9:
                velocity = self.state[3:]
                jacobian[3:, 3:] = -self.drag*(speed*np.eye(3)+np.outer(velocity, velocity)/speed)
            # Second-order state-transition approximation, integrated in <=20ms steps.
            f = np.eye(6)+h*jacobian+0.5*h*h*(jacobian @ jacobian)
            g = np.vstack((0.5*h*h*np.eye(3), h*np.eye(3)))
            self.state = transition(self.state, h, self.drag)
            # Known ground plane: a landed target does not keep falling below the floor.
            if self.state[2] < self.floor and self.state[5] < 0:
                self.state[2], self.state[3:] = self.floor, 0.0
            self.covariance = f @ self.covariance @ f.T + self.noise**2*(g @ g.T)
        self.time = stamp
        return True

    def update(self, position, covariance, stamp):
        if self.time is not None and stamp <= self.time:
            return 'out_of_order'
        if not self.valid(stamp):
            self.reset(position, covariance, stamp)
            return 'initialized'
        self.predict(stamp)
        innovation = np.asarray(position)-self.state[:3]
        s = self.covariance[:3, :3]+covariance
        if innovation @ np.linalg.solve(s, innovation) > 25.0:
            return 'rejected'
        k = np.linalg.solve(s, self.covariance[:3, :]).T
        self.state += k @ innovation
        self.state[2] = max(self.floor, self.state[2])
        a = np.eye(6)
        a[:, :3] -= k
        # Joseph form keeps the covariance positive semidefinite.
        self.covariance = a @ self.covariance @ a.T + k @ covariance @ k.T
        self.observed_at = stamp
        self.count += 1
        return 'updated'

    def forecast(self, horizon=2.0, step=0.02, floor=0.035):
        state = self.state.copy()
        positions, times = [state[:3].copy()], [0.0]
        if state[2] <= floor:
            return np.asarray(positions), np.asarray(times)
        for index in range(1, int(horizon/step)+1):
            state = transition(state, step, self.drag)
            if state[2] <= floor:
                fraction = (positions[-1][2]-floor)/(positions[-1][2]-state[2])
                if 0 <= fraction <= 1:
                    positions.append(positions[-1]+fraction*(state[:3]-positions[-1]))
                    times.append(times[-1]+fraction*step)
                break
            positions.append(state[:3].copy())
            times.append(index*step)
        return np.asarray(positions), np.asarray(times)
