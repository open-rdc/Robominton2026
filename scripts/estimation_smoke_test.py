#!/usr/bin/env python3
"""Sensor/TF/estimator integration, independent truth evaluation, no GUI required."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '88'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='robom1-estimation-')

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import Bool, String
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data


def ns(stamp):
    return stamp.sec*10**9+stamp.nanosec


def point(msg):
    return np.array([msg.point.x, msg.point.y, msg.point.z])


def run_case(aim):
    log_path = Path(os.environ['ROS_LOG_DIR']) / ('aim-{}.log'.format(aim))
    with log_path.open('w') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', '--noninteractive', 'robom1_bringup', 'estimation.launch.py',
             'rviz:=false', 'aim_lidar:='+('true' if aim else 'false'),
             'use_lidar:='+('true' if aim else 'false')],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        node = rclpy.create_node('estimation_smoke')
        truth, estimates, forecasts, statuses, validity = {}, {}, [], [], []
        lidar_measurements, camera_measurements = {}, {}
        image_stamps = set()
        def record_truth(msg):
            truth[ns(msg.header.stamp)] = point(msg)
        def record_estimate(msg):
            estimates[ns(msg.header.stamp)] = point(msg)
        def record_path(msg):
            if len(msg.poses) > 15:
                pose = msg.poses[15]  # 0.30 seconds ahead
                p = pose.pose.position
                forecasts.append((ns(msg.header.stamp), ns(pose.header.stamp), np.array([p.x, p.y, p.z])))
        subscriptions = [
            node.create_subscription(PointStamped, 'shuttle/ground_truth', record_truth, 10),
            node.create_subscription(Image, 'camera/image_raw', lambda msg: image_stamps.add(ns(msg.header.stamp)), qos_profile_sensor_data),
            node.create_subscription(PointStamped, 'shuttle/estimate/position', record_estimate, 10),
            node.create_subscription(RosPath, 'shuttle/estimate/path', record_path, 10),
            node.create_subscription(PointStamped, 'shuttle/estimate/lidar_measurement', lambda msg: lidar_measurements.update({ns(msg.header.stamp): point(msg)}), 10),
            node.create_subscription(PointStamped, 'shuttle/estimate/camera_measurement', lambda msg: camera_measurements.update({ns(msg.header.stamp): point(msg)}), 10),
            node.create_subscription(String, 'shuttle/estimate/status', lambda msg: statuses.append(json.loads(msg.data)), 10),
            node.create_subscription(Bool, 'shuttle/estimate/valid', lambda msg: validity.append(msg.data), 10)]
        try:
            deadline = time.monotonic()+(18.0 if aim else 6.0)
            while time.monotonic() < deadline:
                assert process.poll() is None, log_path.read_text()
                rclpy.spin_once(node, timeout_sec=.02)
            assert len(estimates) >= 10, (len(estimates), log_path.read_text())
            assert any(validity) and not all(validity), 'Missing valid/lost transition'
            assert statuses and statuses[-1]['counts']['camera_size'] > 0
            assert statuses[-1]['use_lidar'] == aim and statuses[-1]['aim_lidar'] == aim, statuses[-1]
            # Verify the perception node has NO truth subscription in the actual ROS graph.
            for topic in ['shuttle/ground_truth', 'shuttle/velocity']:
                assert all(info.node_name != 'shuttle_estimator'
                           for info in node.get_subscriptions_info_by_topic('/'+topic))
            errors = [np.linalg.norm(value-truth[stamp]) for stamp, value in estimates.items() if stamp in truth]
            airborne_errors = [np.linalg.norm(value-truth[stamp]) for stamp, value in estimates.items()
                               if stamp in truth and truth[stamp][2] > .15]
            airborne_images = sum(stamp in truth and truth[stamp][2] > .15 for stamp in image_stamps)
            prediction_errors = []
            stamps = np.array(sorted(truth), dtype=np.int64)
            for start, future, value in forecasts:
                if not len(stamps) or stamps[-1] < future:
                    continue
                closest = int(stamps[np.argmin(np.abs(stamps-future))])
                if abs(closest-future) > 15_000_000:
                    continue
                # Exclude simulated serve discontinuities, which no prior forecast can predict.
                interval = [truth[int(stamp)] for stamp in stamps if start <= stamp <= closest]
                if any(np.linalg.norm(b-a) > 1.0 for a, b in zip(interval, interval[1:])):
                    continue
                prediction_errors.append(float(np.linalg.norm(value-truth[closest])))
            def measurement_report(cache):
                values = [np.linalg.norm(p-truth[t]) for t, p in cache.items() if t in truth]
                return {'samples': len(values), 'rmse_m': float(np.sqrt(np.mean(np.square(values)))) if values else None}
            report = {'aim_lidar': aim, 'samples': len(errors),
                      'counts': statuses[-1]['counts'],
                      'lidar_measurement': measurement_report(lidar_measurements),
                      'camera_size_measurement': measurement_report(camera_measurements),
                      'position_rmse_m': float(np.sqrt(np.mean(np.square(errors)))),
                      'position_max_m': float(np.max(errors)),
                      'airborne_samples': len(airborne_errors),
                      'airborne_image_frames': int(airborne_images),
                      'airborne_position_rmse_m': float(np.sqrt(np.mean(np.square(airborne_errors)))) if airborne_errors else None,
                      'future_0_3s_samples': len(prediction_errors),
                      'future_0_3s_rmse_m': float(np.sqrt(np.mean(np.square(prediction_errors)))) if prediction_errors else None}
            print(json.dumps(report, indent=2), flush=True)
            assert errors and all(math.isfinite(error) for error in errors)
            assert report['position_rmse_m'] < .8, report
            assert len(airborne_errors) >= 3 and report['airborne_position_rmse_m'] < .75, report
            if aim:
                assert report['counts']['camera_lidar'] >= 3, report
                assert report['lidar_measurement']['rmse_m'] < .15, report
                assert len(prediction_errors) >= 2, report
                assert report['future_0_3s_rmse_m'] < .75, report
            else:
                assert report['counts']['camera_lidar'] == 0, report
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            node.destroy_node()
            del subscriptions
            errors = log_path.read_text()
            assert 'Traceback' not in errors and 'process has died' not in errors, errors
        print('PASS: estimation aim_lidar={}'.format(aim), flush=True)


if __name__ == '__main__':
    rclpy.init()
    try:
        run_case(True)
        run_case(False)
        print('Logs:', os.environ['ROS_LOG_DIR'])
    finally:
        rclpy.shutdown()
