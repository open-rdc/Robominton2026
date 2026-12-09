"""Single image stream -> known-size 3D position -> holonomic cmd_vel.

No LiDAR/stereo/ground-truth subscriptions. TF and calibrated CameraInfo are
required for metric localization. The real launch defaults to motion disabled.
"""
import json
import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from robom1_mono_chase.core import (PositionSmoother, approach_velocity, detect_ball,
                                   limit_acceleration, locate_ball, rotation_from_quaternion)


def seconds(stamp):
    return stamp.sec+stamp.nanosec*1e-9


def rigid(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    return np.array([t.x, t.y, t.z]), rotation_from_quaternion(q.x, q.y, q.z, q.w)


class MonoChase(Node):
    def __init__(self):
        super().__init__('mono_chase')
        defaults = dict(ball_diameter=.05, ball_color='white', threshold=180,
                        min_diameter_px=5., max_diameter_px=180., roi_padding_px=80,
                        min_depth=.2, max_depth=5., smoothing_alpha=.4,
                        required_observations=3, observation_timeout=.25, max_image_age=.2,
                        control_rate=20., position_gain=.8, max_speed=.6,
                        acceleration=.6, stop_distance=.45, enable_motion=False,
                        world_frame='odom', base_frame='base_footprint', publish_debug=False)
        self.settings = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        p = self.settings
        positive = ('ball_diameter', 'min_diameter_px', 'max_diameter_px', 'min_depth',
                    'max_depth', 'observation_timeout', 'max_image_age', 'control_rate',
                    'position_gain', 'max_speed', 'acceleration', 'stop_distance')
        if any(not math.isfinite(p[key]) or p[key] <= 0 for key in positive):
            raise ValueError('Dimensions, rates, timeouts and speed limits must be positive')
        if not 0 < p['smoothing_alpha'] <= 1 or p['required_observations'] < 1:
            raise ValueError('Invalid smoothing or confirmation count')
        if p['ball_color'] not in ('white', 'orange') or not 0 <= p['threshold'] <= 255:
            raise ValueError('Invalid color or threshold')
        if p['min_depth'] >= p['max_depth'] or p['min_diameter_px'] >= p['max_diameter_px'] or p['roi_padding_px'] < 1:
            raise ValueError('Invalid depth/diameter interval or ROI padding')
        self.motion = p['enable_motion']
        self.buffer = Buffer(cache_time=Duration(seconds=5.))
        self.listener = TransformListener(self.buffer, self)
        self.filter = PositionSmoother(p['smoothing_alpha'], p['observation_timeout'])
        self.info = self.pending = self.previous = None
        self.handled = -1.
        self.confirmed = 0
        self.observation_valid = False
        self.reason = 'waiting_for_camera'
        self.command = np.zeros(2)
        self.last_control = self.get_clock().now().nanoseconds*1e-9
        self.processing_ms = 0.
        self.frames = self.detections = 0
        self.last_diameter = self.last_depth = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.debug_pub = self.create_publisher(Image, 'mono_chase/debug_image', qos)
        self.camera_point_pub = self.create_publisher(PointStamped, 'mono_chase/camera_position', 10)
        self.point_pub = self.create_publisher(PointStamped, 'mono_chase/position', 10)
        self.target_pub = self.create_publisher(PointStamped, 'mono_chase/target', 10)
        self.valid_pub = self.create_publisher(Bool, 'mono_chase/valid', 10)
        self.status_pub = self.create_publisher(String, 'mono_chase/status', 10)
        self.marker_pub = self.create_publisher(Marker, 'mono_chase/marker', 10)
        self.create_service(SetBool, 'mono_chase/enable_motion', self.enable_motion)
        self.create_timer(.01, self.process_latest)
        self.create_timer(1./p['control_rate'], self.control)
        self.get_logger().info('Monocular {:.0f} mm ball chase, motion={}. Calibration and TF required.'.format(
            p['ball_diameter']*1000, self.motion))

    def on_image(self, msg):
        self.pending = msg  # Replace queued old frames: do not accumulate latency.

    def on_info(self, msg):
        self.info = msg

    def enable_motion(self, request, response):
        self.motion = bool(request.data)
        if not self.motion:
            self.command[:] = 0.
            self.cmd_pub.publish(Twist())
        response.success = True
        response.message = 'motion enabled' if self.motion else 'motion disabled'
        return response

    def lose(self, reason):
        self.observation_valid = False
        self.confirmed = 0
        self.previous = None
        self.reason = reason

    def process_latest(self):
        msg, info, p = self.pending, self.info, self.settings
        if msg is None:
            return
        stamp = seconds(msg.header.stamp)
        now = self.get_clock().now().nanoseconds*1e-9
        if stamp <= self.handled:
            return
        if not 0 <= now-stamp <= p['max_image_age']:
            self.handled = stamp
            self.lose('stale_image')
            return
        if info is None:
            self.lose('waiting_for_calibration')
            return
        if (info.width, info.height, info.header.frame_id) != (msg.width, msg.height, msg.header.frame_id):
            self.handled = stamp
            self.lose('calibration_frame_or_resolution_mismatch')
            return
        self.handled = stamp
        self.frames += 1
        started = time.perf_counter()
        channels = {'mono8': 1, 'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4}.get(msg.encoding)
        if channels is None or msg.step < msg.width*channels or len(msg.data) != msg.height*msg.step:
            self.lose('unsupported_image_format')
            return
        frame = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, :msg.width*channels].reshape(msg.height, msg.width, channels)
        if channels == 1:
            frame = frame[:, :, 0]
        elif msg.encoding in ('rgb8', 'rgba8'):
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR if channels == 3 else cv2.COLOR_RGBA2BGR)
        elif channels == 4:
            frame = frame[:, :, :3]
        ball = detect_ball(frame, self.previous, p['min_diameter_px'], p['max_diameter_px'],
                           p['threshold'], p['roi_padding_px'], p['ball_color'])
        if p['publish_debug'] and self.debug_pub.get_subscription_count() > 0:
            debug = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame.copy()
            if ball is not None:
                cv2.circle(debug, (int(round(ball.u)), int(round(ball.v))), int(round(ball.diameter/2)), (0, 0, 255), 2)
                cv2.putText(debug, '{:.1f}px / {:.0f}mm prior'.format(ball.diameter, p['ball_diameter']*1000),
                            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 1)
            annotated = Image()
            annotated.header = msg.header
            annotated.height, annotated.width = msg.height, msg.width
            annotated.encoding, annotated.step = 'bgr8', msg.width*3
            annotated.data = debug.tobytes()
            self.debug_pub.publish(annotated)
        if ball is None:
            self.lose('not_detected')
            return
        try:
            optical = locate_ball(ball, info.k, info.d, info.distortion_model, p['ball_diameter'])
        except (ValueError, cv2.error):
            self.lose('invalid_calibration')
            return
        if not np.all(np.isfinite(optical)) or not p['min_depth'] <= optical[2] <= p['max_depth']:
            self.lose('range_out_of_bounds')
            return
        camera_point = PointStamped()
        camera_point.header = msg.header
        camera_point.point = Point(x=float(optical[0]), y=float(optical[1]), z=float(optical[2]))
        self.camera_point_pub.publish(camera_point)
        self.processing_ms = (time.perf_counter()-started)*1000
        try:
            transform = self.buffer.lookup_transform(p['world_frame'], msg.header.frame_id,
                                                     Time.from_msg(msg.header.stamp))
        except TransformException:
            self.lose('waiting_for_observation_tf')
            return
        origin, rotation = rigid(transform)
        position = origin+rotation @ optical
        if not self.filter.update(position, stamp):
            return
        self.previous = ball
        self.confirmed += 1
        self.detections += 1
        self.last_diameter, self.last_depth = ball.diameter, float(optical[2])
        self.observation_valid = True
        self.reason = 'tracking' if self.confirmed >= p['required_observations'] else 'confirming'
        point = PointStamped()
        point.header.stamp, point.header.frame_id = msg.header.stamp, p['world_frame']
        point.point = Point(x=float(self.filter.position[0]), y=float(self.filter.position[1]),
                            z=float(self.filter.position[2]))
        self.point_pub.publish(point)
        marker = Marker()
        marker.header, marker.ns, marker.id = point.header, 'mono_chase', 0
        marker.type, marker.action = Marker.SPHERE, Marker.ADD
        marker.pose.position = point.point
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = .10
        marker.color.r, marker.color.b, marker.color.a = 1., 1., 1.
        marker.lifetime = Duration(seconds=p['observation_timeout']).to_msg()
        self.marker_pub.publish(marker)
        self.processing_ms = (time.perf_counter()-started)*1000

    def control(self):
        p = self.settings
        now = self.get_clock().now().nanoseconds*1e-9
        dt = now-self.last_control
        self.last_control = now
        fresh = (self.observation_valid and self.filter.stamp is not None
                 and 0 <= now-self.filter.stamp <= p['observation_timeout']
                 and self.confirmed >= p['required_observations'])
        desired = np.zeros(2)
        distance = None
        reason = self.reason
        if fresh:
            try:
                base_tf = self.buffer.lookup_transform(p['world_frame'], p['base_frame'], Time())
                base_stamp = seconds(base_tf.header.stamp)
                if base_stamp != 0 and not 0 <= now-base_stamp <= p['observation_timeout']:
                    raise ValueError('stale_base_tf')
                origin, rotation = rigid(base_tf)
                yaw = math.atan2(rotation[1, 0], rotation[0, 0])
                desired, distance = approach_velocity(self.filter.position, origin, yaw,
                    p['position_gain'], p['max_speed'], p['stop_distance'])
                reason = 'arrived' if distance <= p['stop_distance']+.04 else 'approaching'
                target = PointStamped()
                target.header.frame_id, target.header.stamp = p['world_frame'], self.get_clock().now().to_msg()
                target.point = Point(x=float(self.filter.position[0]), y=float(self.filter.position[1]), z=0.)
                self.target_pub.publish(target)
            except (TransformException, ValueError):
                fresh, reason = False, 'missing_or_stale_base_tf'
        elif self.filter.stamp is not None and now-self.filter.stamp > p['observation_timeout']:
            reason = 'observation_timeout'
        if fresh and self.motion:
            self.command = limit_acceleration(self.command, desired, p['acceleration'], min(max(dt, 0.), .1))
        else:
            # Fail closed on loss/disabled motion: no old goal remains latched.
            self.command[:] = 0.
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = map(float, self.command)
        self.cmd_pub.publish(cmd)
        self.valid_pub.publish(Bool(data=bool(fresh)))
        self.status_pub.publish(String(data=json.dumps(dict(
            valid=bool(fresh), motion_enabled=bool(self.motion), state=reason,
            frames=self.frames, detections=self.detections, distance_m=distance,
            diameter_px=self.last_diameter, optical_depth_m=self.last_depth,
            processing_ms=self.processing_ms,
            observation_age_s=None if self.filter.stamp is None else now-self.filter.stamp))))


def main(args=None):
    rclpy.init(args=args)
    cv2.setNumThreads(1)
    node = MonoChase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
