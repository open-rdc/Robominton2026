"""Deterministic 50mm ball camera fixture, not badminton aerodynamics.

Only the fixture/test knows target truth. The controller receives images + TF.
Camera mount matches the existing robom1_description model.
"""
import math
import json

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import SetBool, Trigger
from std_msgs.msg import String

from robom1_mono_chase.ballistics import thrown_ball
from visualization_msgs.msg import Marker


class CameraFixture(Node):
    def __init__(self):
        super().__init__('mono_camera_fixture')
        self.diameter = float(self.declare_parameter('ball_diameter', .05).value)
        self.motion = self.declare_parameter('motion', 'fixed').value
        self.encoding = self.declare_parameter('encoding', 'bgr8').value
        self.camera_pitch = float(self.declare_parameter('camera_pitch', 0.).value)
        self.focal = float(self.declare_parameter('camera_focal', 500.).value)
        self.throw_time_scale = float(self.declare_parameter('throw_time_scale', 1.).value)
        if not math.isfinite(self.throw_time_scale) or not 0 < self.throw_time_scale <= 1:
            raise ValueError('throw_time_scale must be finite and in (0, 1]')
        self.throw_delay = float(self.declare_parameter('throw_delay', 3.).value)
        self.throw_offset = np.asarray(self.declare_parameter('throw_position', [2., .6, 1.]).value)
        self.throw_velocity_local = np.asarray(self.declare_parameter('throw_velocity', [-.6, -.05, 1.5]).value)
        self.throw_origin = self.throw_velocity = self.throw_started = None
        self.history = []
        if self.focal <= 0 or self.diameter <= 0 or not -.5 < self.camera_pitch < 1.5:
            raise ValueError('Invalid camera or target settings')
        self.base = np.array([1., 0., 0.])
        self.yaw = 0.
        self.have_odom = False
        self.visible = self.publish_images = True
        self.started = self.get_clock().now().nanoseconds*1e-9
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, 'camera/camera_info', qos_profile_sensor_data)
        self.truth_pub = self.create_publisher(PointStamped, 'mono_fixture/ground_truth', 10)
        self.marker_pub = self.create_publisher(Marker, 'mono_fixture/marker', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_service(SetBool, 'mono_fixture/visible', self.on_visible)
        self.create_service(SetBool, 'mono_fixture/publish_images', self.on_publish)
        self.create_service(Trigger, 'mono_fixture/throw', self.on_throw)
        self.throw_pub = self.create_publisher(String, 'mono_fixture/throw_state', 10)
        self.create_timer(1/30., self.step)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.base[:] = [p.x, p.y, p.z]
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.have_odom = True

    def on_visible(self, request, response):
        self.visible = request.data
        response.success = True
        return response

    def on_publish(self, request, response):
        self.publish_images = request.data
        response.success = True
        return response

    def reset_throw(self, delay=0.):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        self.throw_origin = self.base+rotation @ self.throw_offset
        self.throw_velocity = rotation @ self.throw_velocity_local
        self.throw_started = self.get_clock().now().nanoseconds*1e-9+delay
        self.history = []

    def on_throw(self, request, response):
        del request
        if not self.have_odom or self.motion != 'throw':
            response.success, response.message = False, 'Use motion:=throw and wait for odometry.'
            return response
        self.reset_throw()
        response.success, response.message = True, 'Thrown from configured offset relative to the current base.'
        return response

    def step(self):
        if not self.have_odom:
            return
        now = self.get_clock().now()
        age = now.nanoseconds*1e-9-self.started
        target = np.array([3., .6, 1.])
        if self.motion == 'oscillate':
            target[1] += .3*math.sin(.5*age)
        elif self.motion == 'throw':
            if self.throw_started is None:
                self.reset_throw(self.throw_delay)
            elapsed = now.nanoseconds*1e-9-self.throw_started
            target, landed, landing_time = thrown_ball(
                self.throw_origin, self.throw_velocity, elapsed, self.diameter/2, time_scale=self.throw_time_scale)
            self.throw_pub.publish(String(data=json.dumps(dict(
                elapsed_s=elapsed, landed=bool(landed), phase=('waiting' if elapsed < 0 else ('landed' if landed else 'flight')), landing_time_s=landing_time, time_scale=self.throw_time_scale))))
            if not self.history or np.linalg.norm(target-self.history[-1]) > .005:
                self.history.append(target.copy())
        stamp = now.to_msg()
        truth = PointStamped()
        truth.header.frame_id, truth.header.stamp = 'odom', stamp
        truth.point = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
        self.truth_pub.publish(truth)
        marker = Marker()
        marker.header, marker.ns, marker.id = truth.header, 'fixture', 0
        marker.type, marker.action = Marker.SPHERE, Marker.ADD
        marker.pose.position, marker.pose.orientation.w = truth.point, 1.
        marker.scale.x = marker.scale.y = marker.scale.z = self.diameter
        marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.
        self.marker_pub.publish(marker)
        if self.motion == 'throw':
            line = Marker()
            line.header, line.ns, line.id = truth.header, 'fixture', 1
            line.type, line.action = Marker.LINE_STRIP, Marker.ADD
            line.pose.orientation.w, line.scale.x = 1., .012
            line.color.b, line.color.g, line.color.a = 1., .6, 1.
            line.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in self.history]
            self.marker_pub.publish(line)
            label = Marker()
            label.header, label.ns, label.id = truth.header, 'fixture', 2
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.orientation.w, label.scale.z = 1., .12
            label.pose.position = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]+.18))
            label.color.r = label.color.g = label.color.b = label.color.a = 1.
            label.text = ('THROW IN {:.1f}s'.format(-elapsed) if elapsed < 0 else ('LANDED' if landed else 'IN FLIGHT'))
            label.text += ' (ball speed x{:.2f})'.format(self.throw_time_scale)
            self.marker_pub.publish(label)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name, joints.position = ['lidar_pitch_joint', 'racket_swing_joint'], [0., -.35]
        self.joint_pub.publish(joints)
        if not self.publish_images:
            return
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
        camera = self.base+rotation @ np.array([.12, 0., 1.])
        cp, sp = math.cos(self.camera_pitch), math.sin(self.camera_pitch)
        mount = np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
        local = (rotation @ mount).T @ (target-camera)
        width, height, focal = 640, 480, self.focal
        image = np.full((height, width, 3), (35, 45, 25), np.uint8)
        if self.visible and local[0] > .05 and (self.motion != 'throw' or elapsed >= 0):
            u, v = width/2-focal*local[1]/local[0], height/2-focal*local[2]/local[0]
            radius = max(1, int(focal*self.diameter/(2*local[0])))
            if -radius <= u < width+radius and -radius <= v < height+radius:
                cv2.circle(image, (int(round(float(u))), int(round(float(v)))), radius, (245,)*3, -1)
        msg = Image()
        msg.header.frame_id, msg.header.stamp = 'camera_optical_frame', stamp
        if self.encoding == 'mono8':
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        elif self.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        msg.width, msg.height, msg.encoding = width, height, self.encoding
        msg.step = width if self.encoding == 'mono8' else width*3
        msg.data = image.tobytes()
        info = CameraInfo()
        info.header, info.width, info.height = msg.header, width, height
        info.distortion_model, info.d = 'plumb_bob', [0.]*5
        info.k = [focal, 0., width/2, 0., focal, height/2, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [focal, 0., width/2, 0., 0., focal, height/2, 0., 0., 0., 1., 0.]
        self.info_pub.publish(info)
        self.image_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    cv2.setNumThreads(1)
    node = CameraFixture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
