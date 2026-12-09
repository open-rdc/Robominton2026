"""No ROS, LiDAR, stereo, simulator truth, neural network or flight-model dependency."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class Ball:
    u: float
    v: float
    diameter: float


def detect_ball(image, previous=None, min_diameter=5.0, max_diameter=180.0,
                threshold=180, roi_padding=80, color='white'):
    """Threshold + compact component; restrict search to the last detection ROI.

    On an ROI miss return None: the caller can reacquire in the full image next
    frame. Backgrounds containing similar circles can cause false detections.
    """
    height, width = image.shape[:2]
    x0 = y0 = 0
    x1, y1 = width, height
    if previous is not None:
        margin = max(roi_padding, int(previous.diameter*3))
        x0, x1 = max(0, int(previous.u)-margin), min(width, int(previous.u)+margin+1)
        y0, y1 = max(0, int(previous.v)-margin), min(height, int(previous.v)+margin+1)
    crop = image[y0:y1, x0:x1]
    if crop.ndim == 2:
        if color != 'white':
            return None
        mask = cv2.inRange(crop, threshold, 255)
    elif color == 'white':
        mask = cv2.inRange(crop, (threshold,)*3, (255,)*3)
    elif color == 'orange':
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 100, 100), (25, 255, 255))
    else:
        raise ValueError('color must be white or orange')
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        diameter = (w+h)/2.0  # pixel coverage, including boundary pixels
        if not min_diameter <= diameter <= max_diameter or not .65 <= w/h <= 1.55:
            continue
        # Do not derive range from a ball clipped by the image or ROI boundary.
        if x <= 0 or y <= 0 or x+w >= crop.shape[1] or y+h >= crop.shape[0]:
            continue
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0 or 4*math.pi*area/(perimeter*perimeter) < .55:
            continue
        moments = cv2.moments(contour)
        if moments['m00'] <= 0:
            continue
        ball = Ball(x0+moments['m10']/moments['m00'], y0+moments['m01']/moments['m00'], diameter)
        score = -area if previous is None else math.hypot(ball.u-previous.u, ball.v-previous.v)
        candidates.append((score, ball))
    return min(candidates, key=lambda item: item[0])[1] if candidates else None


def locate_ball(ball, k, distortion, distortion_model, physical_diameter=.05):
    """Estimate optical XYZ from known diameter. fx*D/d is the pinhole approximation.

    Correct five points, rather than undistorting a whole frame. The apparent
    silhouette diameter is assumed to represent a sphere's physical diameter.
    """
    k = np.asarray(k, dtype=float).reshape(3, 3)
    d = np.asarray(distortion, dtype=float)
    if (not np.all(np.isfinite(k)) or not np.all(np.isfinite(d))
            or k[0, 0] <= 0 or k[1, 1] <= 0 or physical_diameter <= 0 or ball.diameter <= 0):
        raise ValueError('Invalid camera calibration or ball diameter')
    r = ball.diameter/2
    pixels = np.array([[ball.u, ball.v], [ball.u-r, ball.v], [ball.u+r, ball.v],
                       [ball.u, ball.v-r], [ball.u, ball.v+r]], dtype=np.float64).reshape(-1, 1, 2)
    if distortion_model == 'equidistant':
        if len(d) != 4:
            raise ValueError('Equidistant requires four distortion coefficients')
        points = cv2.fisheye.undistortPoints(pixels, k, d).reshape(-1, 2)
    elif distortion_model in ('', 'plumb_bob', 'rational_polynomial'):
        points = cv2.undistortPoints(pixels, k, d if len(d) else None).reshape(-1, 2)
    else:
        raise ValueError('Unsupported distortion model: '+distortion_model)
    diameter = (np.linalg.norm(points[2]-points[1])+np.linalg.norm(points[4]-points[3]))/2
    if not np.isfinite(diameter) or diameter <= 0:
        raise ValueError('Invalid apparent diameter')
    z = physical_diameter/diameter
    return np.r_[points[0]*z, z]


def rotation_from_quaternion(x, y, z, w):
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class PositionSmoother:
    def __init__(self, alpha=.4, reset_after=.3):
        self.alpha, self.reset_after = alpha, reset_after
        self.position = self.stamp = None
        self.samples = 0

    def update(self, point, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            return False
        if self.stamp is None or stamp-self.stamp > self.reset_after:
            self.position, self.samples = np.asarray(point).copy(), 1
        else:
            self.position += self.alpha*(point-self.position)
            self.samples += 1
        self.stamp = stamp
        return True


def approach_velocity(target, base_position, yaw, gain=.8, max_speed=.6,
                      stop_distance=.45):
    """Omnidirectional base: horizontal projection of current position, not landing."""
    error = np.asarray(target)[:2]-np.asarray(base_position)[:2]
    distance = float(np.linalg.norm(error))
    if distance <= stop_distance:
        return np.zeros(2), distance
    speed = min(max_speed, gain*(distance-stop_distance))
    world = error*(speed/distance)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c*world[0]+s*world[1], -s*world[0]+c*world[1]]), distance


def limit_acceleration(previous, desired, acceleration, dt):
    delta = np.asarray(desired)-previous
    magnitude = np.linalg.norm(delta)
    return np.asarray(previous)+delta*min(1., acceleration*max(0., dt)/max(magnitude, 1e-12))
