"""ROS adapter: image/CameraInfo + scan + acquisition-time TF, never shuttle truth."""
from collections import OrderedDict
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from robom1_perception.estimation import FlightFilter, camera_observation, detect_white_ball, fuse_scan


def stamp_ns(stamp):
    return stamp.sec*10**9+stamp.nanosec


def rigid(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return np.array([t.x, t.y, t.z]), rotation


class ShuttleEstimator(Node):
    def __init__(self):
        super().__init__('shuttle_estimator')
        def parameter(name, default):
            return self.declare_parameter(name, default).value
        self.radius = float(parameter('shuttle_radius', 0.035))
        self.timeout = float(parameter('track_timeout', 0.5))
        self.horizon = float(parameter('prediction_horizon', 2.0))
        self.sync = float(parameter('sync_tolerance', 0.005))
        self.aim = bool(parameter('aim_lidar', True))
        self.use_lidar = bool(parameter('use_lidar', True))
        self.aim_lead = float(parameter('aim_lead_time', 0.1))
        self.previous_aim = None
        self.track = FlightFilter(float(parameter('shuttle_drag', 0.12)), self.timeout,
                                  float(parameter('acceleration_noise', 4.0)), self.radius)
        if self.radius <= 0 or self.timeout <= 0 or self.horizon <= 0 or self.sync < 0:
            raise ValueError('Positive radius, timeout, horizon and nonnegative sync tolerance required')
        self.buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.buffer, self)
        self.images, self.scans = OrderedDict(), OrderedDict()
        self.info = None
        self.last_processed = -1
        self.last_source = 'waiting'
        self.measurement_rejected = False
        self.counts = {'camera_lidar': 0, 'camera_size': 0, 'rejected': 0, 'tf_dropped': 0, 'frames': 0, 'published': 0}
        self.position_pub = self.create_publisher(PointStamped, 'shuttle/estimate/position', 10)
        self.state_pub = self.create_publisher(PoseWithCovarianceStamped, 'shuttle/estimate/state', 10)
        self.velocity_pub = self.create_publisher(Vector3Stamped, 'shuttle/estimate/velocity', 10)
        self.measurement_pub = self.create_publisher(PointStamped, 'shuttle/estimate/measurement', 10)
        self.lidar_measurement_pub = self.create_publisher(PointStamped, 'shuttle/estimate/lidar_measurement', 10)
        self.camera_measurement_pub = self.create_publisher(PointStamped, 'shuttle/estimate/camera_measurement', 10)
        self.path_pub = self.create_publisher(Path, 'shuttle/estimate/path', 10)
        self.valid_pub = self.create_publisher(Bool, 'shuttle/estimate/valid', 10)
        self.status_pub = self.create_publisher(String, 'shuttle/estimate/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'shuttle/estimate/markers', 10)
        self.pitch_pub = self.create_publisher(Float64, 'lidar_pitch/command', 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.02, self.process)
        self.was_valid = False
        self.get_logger().info('Sensor-only estimator: use_lidar={}, aim_lidar={}'.format(self.use_lidar, self.aim))

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        self.images[stamp_ns(msg.header.stamp)] = (msg, time.monotonic())
        while len(self.images) > 20:
            self.images.popitem(last=False)

    def on_scan(self, msg):
        self.scans[stamp_ns(msg.header.stamp)] = msg
        while len(self.scans) > 30:
            self.scans.popitem(last=False)

    def transform(self, frame, stamp):
        return rigid(self.buffer.lookup_transform('odom', frame, Time.from_msg(stamp)))

    def process(self):
        for ns, (image, arrived) in list(self.images.items()):
            if ns <= self.last_processed:
                del self.images[ns]
                continue
            if self.info is None or self.info.header.frame_id != image.header.frame_id:
                continue
            if (self.info.width, self.info.height) != (image.width, image.height):
                del self.images[ns]
                continue
            if image.encoding != 'bgr8' or image.step < image.width*3 or len(image.data) != image.height*image.step:
                del self.images[ns]
                continue
            try:
                origin, rotation = self.transform(image.header.frame_id, image.header.stamp)
                base_origin, base_rotation = self.transform('base_footprint', image.header.stamp)
                del base_origin
                # Actual joint TF is used, not the commanded pitch angle.
                lidar_origin, lidar_rotation = self.transform('lidar_link', image.header.stamp)
            except TransformException:
                if time.monotonic()-arrived > 0.3:
                    self.counts['tf_dropped'] += 1
                    del self.images[ns]
                continue
            scan = None
            if self.scans:
                nearest = min(self.scans, key=lambda key: abs(key-ns))
                if abs(nearest-ns)*1e-9 <= self.sync:
                    scan = self.scans[nearest]
            # Give an independently delivered matching scan a short chance to arrive.
            if scan is None and time.monotonic()-arrived < 0.12:
                continue
            frame = np.frombuffer(bytes(image.data), dtype=np.uint8).reshape(
                image.height, image.step)[:, :image.width*3].reshape(image.height, image.width, 3)
            detection = detect_white_ball(frame)
            stamp = ns*1e-9
            source = 'coasting'
            if detection is not None:
                intrinsic = (self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5])
                if min(intrinsic[:2]) <= 0:
                    del self.images[ns]
                    continue
                direction, position, covariance = camera_observation(
                    detection, intrinsic, origin, rotation, self.radius)
                source = 'camera_size'
                if self.use_lidar and scan is not None and len(scan.ranges) > 1:
                    try:
                        scan_origin, scan_rotation = self.transform(scan.header.frame_id, scan.header.stamp)
                        # Non-instantaneous real scans need per-return deskew before use.
                        if scan.time_increment != 0.0:
                            raise ValueError('rolling_scan')
                        angles = scan.angle_min+np.arange(len(scan.ranges))*scan.angle_increment
                        fused = fuse_scan(detection, intrinsic, origin, rotation,
                                          scan_origin, scan_rotation, angles, scan.ranges,
                                          self.radius, scan.range_min, scan.range_max)
                        if fused is not None:
                            position, covariance = fused, np.eye(3)*0.035**2
                            source = 'camera_lidar'
                    except (TransformException, ValueError):
                        pass  # Camera-only, explicitly lower-confidence fallback.
                result = self.track.update(position, covariance, stamp)
                if result in ('initialized', 'updated'):
                    self.measurement_rejected = False
                    self.counts[source] += 1
                    measurement = PointStamped()
                    measurement.header.stamp = image.header.stamp
                    measurement.header.frame_id = 'odom'
                    measurement.point = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
                    self.measurement_pub.publish(measurement)
                    publisher = self.lidar_measurement_pub if source == 'camera_lidar' else self.camera_measurement_pub
                    publisher.publish(measurement)
                else:
                    self.measurement_rejected = True
                    self.counts['rejected'] += 1
                    source = 'rejected'
                if self.aim:
                    # Camera-size prior bootstraps pitch without looking at truth.
                    # After range acquisition the tracked distance improves parallax compensation.
                    depth = float(np.dot(self.track.state[:3]-origin, direction)) if self.track.valid(stamp) else 0.0
                    target = origin+max(0.1, depth)*direction if depth > 0 else position
                    local = base_rotation.T @ (target-lidar_origin)
                    pitch = math.atan2(local[2], local[0])
                    rate = 0.0
                    if self.previous_aim is not None:
                        previous_time, previous_pitch = self.previous_aim
                        if 0 < stamp-previous_time < self.timeout:
                            rate = float(np.clip((pitch-previous_pitch)/(stamp-previous_time), -2.0, 2.0))
                    self.previous_aim = stamp, pitch
                    # Bearing-derived lead compensates one sensor period; no truth feed-forward.
                    self.pitch_pub.publish(Float64(data=float(np.clip(pitch+self.aim_lead*rate, -0.6, 1.2))))
            elif self.track.valid(stamp):
                self.track.predict(stamp)
            self.counts['frames'] += 1
            self.last_source = source
            self.last_processed = ns
            del self.images[ns]
            if self.track.valid(stamp) and not self.measurement_rejected:
                self.counts['published'] += 1
                self.publish_estimate(image.header.stamp)
        now = self.get_clock().now().nanoseconds*1e-9
        valid = self.track.valid(now) and not self.measurement_rejected
        self.valid_pub.publish(Bool(data=valid))
        if self.was_valid and not valid:
            empty = Path()
            empty.header.frame_id = 'odom'
            empty.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(empty)
            self.marker_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        self.was_valid = valid
        self.status_pub.publish(String(data=json.dumps({
            'use_lidar': self.use_lidar, 'aim_lidar': self.aim,
            'valid': valid, 'source': self.last_source if valid else 'lost',
            'samples': self.track.count, 'counts': self.counts,
            'last_observation_age': None if self.track.observed_at is None else now-self.track.observed_at})))

    def publish_estimate(self, stamp):
        position = PointStamped()
        position.header.frame_id, position.header.stamp = 'odom', stamp
        position.point = Point(**dict(zip(('x', 'y', 'z'), map(float, self.track.state[:3]))))
        self.position_pub.publish(position)
        state = PoseWithCovarianceStamped()
        state.header = position.header
        state.pose.pose.position = position.point
        state.pose.pose.orientation.w = 1.0
        # Position covariance only. Orientation is unobserved, not an estimated shuttle attitude.
        covariance = np.zeros((6, 6))
        covariance[:3, :3] = self.track.covariance[:3, :3]
        covariance[3:, 3:] = np.eye(3)*1e6
        state.pose.covariance = covariance.flatten().tolist()
        self.state_pub.publish(state)
        velocity = Vector3Stamped()
        velocity.header = position.header
        velocity.vector.x, velocity.vector.y, velocity.vector.z = map(float, self.track.state[3:])
        self.velocity_pub.publish(velocity)
        path = Path()
        path.header = position.header
        points, times = self.track.forecast(self.horizon, floor=self.radius)
        # Require several accepted observations before advertising a future trajectory.
        if self.track.count >= 4:
            for point, dt in zip(points, times):
                pose = PoseStamped()
                pose.header.frame_id = 'odom'
                pose.header.stamp = Time(nanoseconds=stamp_ns(stamp)+int(dt*1e9)).to_msg()
                pose.pose.position = Point(x=float(point[0]), y=float(point[1]), z=float(point[2]))
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
        self.path_pub.publish(path)
        markers = MarkerArray()
        point_marker = Marker()
        point_marker.header, point_marker.ns, point_marker.id = position.header, 'estimate', 0
        point_marker.type, point_marker.action = Marker.SPHERE, Marker.ADD
        point_marker.pose.orientation.w = 1.0
        point_marker.pose.position = position.point
        point_marker.scale.x = point_marker.scale.y = point_marker.scale.z = 0.12
        point_marker.color.r, point_marker.color.b, point_marker.color.a = 1.0, 1.0, 1.0
        point_marker.lifetime = Duration(seconds=self.timeout).to_msg()
        markers.markers.append(point_marker)
        line = Marker()
        line.header, line.ns, line.id = position.header, 'estimate', 1
        line.type, line.action = Marker.LINE_STRIP, Marker.ADD if path.poses else Marker.DELETE
        line.pose.orientation.w, line.scale.x = 1.0, 0.025
        line.color.r, line.color.b, line.color.a = 1.0, 1.0, 1.0
        line.points = [pose.pose.position for pose in path.poses]
        line.lifetime = point_marker.lifetime
        markers.markers.append(line)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = ShuttleEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
