"""Optional OpenCV V4L2 source. Requires a ROS camera-calibration YAML file.

Frame timestamps are host read-completion times, not hardware exposure times.
Use the camera vendor's ROS driver when acquisition timestamps are available.
"""
from pathlib import Path
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml


class UsbCamera(Node):
    def __init__(self):
        super().__init__('mono_usb_camera')
        device = self.declare_parameter('device', '/dev/video0').value
        filename = self.declare_parameter('calibration', '').value
        self.frame = self.declare_parameter('frame_id', 'camera_optical_frame').value
        fps = float(self.declare_parameter('fps', 30.).value)
        if not filename or fps <= 0:
            raise ValueError('A calibration YAML path and positive fps are required')
        calibration = yaml.safe_load(Path(filename).read_text())
        self.info = CameraInfo()
        self.info.width, self.info.height = int(calibration['image_width']), int(calibration['image_height'])
        self.info.distortion_model = calibration['distortion_model']
        self.info.k = list(map(float, calibration['camera_matrix']['data']))
        self.info.d = list(map(float, calibration['distortion_coefficients']['data']))
        self.info.r = list(map(float, calibration['rectification_matrix']['data']))
        self.info.p = list(map(float, calibration['projection_matrix']['data']))
        if self.info.width <= 0 or self.info.height <= 0 or self.info.k[0] <= 0 or self.info.k[4] <= 0:
            raise ValueError('Invalid camera calibration')
        self.capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.info.width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.info.height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.capture.isOpened():
            raise RuntimeError('Could not open '+device)
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, 'camera/camera_info', qos_profile_sensor_data)
        self.last_warning = 0.
        self.create_timer(1/fps, self.step)

    def step(self):
        ok, frame = self.capture.read()
        if not ok:
            if time.monotonic()-self.last_warning > 2:
                self.get_logger().warning('Camera read failed; no image published, chase watchdog will stop.')
                self.last_warning = time.monotonic()
            return
        if frame.shape[:2] != (self.info.height, self.info.width):
            if time.monotonic()-self.last_warning > 2:
                self.get_logger().error('Camera resolution does not match calibration; refusing to publish.')
                self.last_warning = time.monotonic()
            return
        msg = Image()
        msg.header.frame_id, msg.header.stamp = self.frame, self.get_clock().now().to_msg()
        msg.height, msg.width = frame.shape[:2]
        msg.encoding, msg.step, msg.data = 'bgr8', msg.width*3, frame.tobytes()
        self.info.header = msg.header
        self.info_pub.publish(self.info)
        self.image_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    cv2.setNumThreads(1)
    node = UsbCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.capture.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
