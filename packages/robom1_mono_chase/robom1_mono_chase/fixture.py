"""Deterministic 50mm ball camera fixture, not badminton aerodynamics.

Only the fixture/test knows target truth. The controller receives images + TF.
Camera mount matches the existing robom1_description model.
"""
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker


class CameraFixture(Node):
    def __init__(self):
        super().__init__('mono_camera_fixture')
        self.diameter = float(self.declare_parameter('ball_diameter', .05).value)
        self.motion = self.declare_parameter('motion', 'fixed').value
        self.encoding = self.declare_parameter('encoding', 'bgr8').value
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

    def step(self):
        if not self.have_odom:
            return
        now = self.get_clock().now()
        age = now.nanoseconds*1e-9-self.started
        target = np.array([3., .6, 1.])
        if self.motion == 'oscillate':
            target[1] += .3*math.sin(.5*age)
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
        joints = JointState()
        joints.header.stamp = stamp
        joints.name, joints.position = ['lidar_pitch_joint', 'racket_swing_joint'], [0., -.35]
        self.joint_pub.publish(joints)
        if not self.publish_images:
            return
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
        camera = self.base+rotation @ np.array([.12, 0., 1.])
        local = rotation.T @ (target-camera)
        width, height, focal = 640, 480, 500.
        image = np.full((height, width, 3), (35, 45, 25), np.uint8)
        if self.visible and local[0] > .05:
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
