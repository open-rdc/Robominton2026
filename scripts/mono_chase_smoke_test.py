#!/usr/bin/env python3
"""Closed-loop mono chase, visibility loss, input dropout and disabled-motion checks."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '89'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='mono-chase-')

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from sensor_msgs.msg import Image, JointState
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool


def ns(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec


def point(msg):
    return np.array([msg.point.x, msg.point.y, msg.point.z])


def run(encoding, initially_enabled, motion='fixed'):
    log_path = Path(os.environ['ROS_LOG_DIR'])/(encoding+'.log')
    with log_path.open('w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', '--noninteractive', 'robom1_mono_chase', 'sim.launch.py',
            'rviz:=false', 'motion:='+motion, 'encoding:='+encoding, 'debug:='+str(encoding == 'mono8').lower(),
            'enable_motion:='+str(initially_enabled).lower()],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = rclpy.create_node('mono_smoke')
        odom, states, commands, estimates, truth = [], [], [], {}, {}
        debug_frames = []
        joints = []
        subscriptions = [
            node.create_subscription(JointState, 'joint_states', lambda msg: joints.append(msg), 10),
            node.create_subscription(Image, 'mono_chase/debug_image', lambda msg: debug_frames.append(msg), qos_profile_sensor_data),
            node.create_subscription(Odometry, 'odom', lambda msg: odom.append(msg), 10),
            node.create_subscription(String, 'mono_chase/status', lambda msg: states.append(json.loads(msg.data)), 10),
            node.create_subscription(Twist, 'cmd_vel', lambda msg: commands.append((msg.linear.x, msg.linear.y)), 10),
            node.create_subscription(PointStamped, 'mono_chase/position', lambda msg: estimates.update({ns(msg): point(msg)}), 10),
            node.create_subscription(PointStamped, 'mono_fixture/ground_truth', lambda msg: truth.update({ns(msg): point(msg)}), 10)]
        def spin(duration):
            deadline = time.monotonic()+duration
            while time.monotonic() < deadline:
                assert process.poll() is None, log_path.read_text()
                rclpy.spin_once(node, timeout_sec=.01)
        def service(topic, enabled):
            client = node.create_client(SetBool, topic)
            assert client.wait_for_service(timeout_sec=2.)
            future = client.call_async(SetBool.Request(data=enabled))
            deadline = time.monotonic()+2
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
            assert future.done() and future.result().success
            node.destroy_client(client)
        try:
            spin(2.5)
            assert states and any(s['valid'] for s in states), (states[-5:], log_path.read_text())
            if not initially_enabled:
                assert all(math.hypot(x, y) < 1e-9 for x, y in commands)
                assert abs(odom[-1].pose.pose.position.x-1.) < .01
                service('mono_chase/enable_motion', True)
                spin(1.2)
            assert any(math.hypot(x, y) > .1 for x, y in commands)
            expected = {name+'_wheel_joint' for name in
                        ('front_left', 'front_right', 'rear_left', 'rear_right')}
            # The fixture also publishes independent racket/LiDAR joint states.
            wheel_states = [msg for msg in joints if expected.intersection(msg.name)]
            assert wheel_states and all(set(msg.name) == expected for msg in wheel_states)
            assert not any(name.endswith('_steer_joint') for msg in joints for name in msg.name)
            assert any(len(msg.velocity) == 4 and max(abs(v) for v in msg.velocity) > 1
                       for msg in wheel_states)
            assert all(abs(v) <= 40.000001 for msg in wheel_states for v in msg.velocity)
            service('mono_fixture/visible', False)
            spin(1.2)
            assert not states[-1]['valid']
            assert all(math.hypot(x, y) < 1e-9 for x, y in commands[-5:])
            assert math.hypot(odom[-1].twist.twist.linear.x, odom[-1].twist.twist.linear.y) < .01
            service('mono_fixture/visible', True)
            spin(8.)
            base = odom[-1].pose.pose.position
            latest_target = next(reversed(truth.values()))
            distance = math.hypot(base.x-latest_target[0], base.y-latest_target[1])
            assert .25 < distance < .65, (distance, states[-1], log_path.read_text())
            assert states[-1]['valid'] and states[-1]['motion_enabled']
            assert math.hypot(*commands[-1]) < .12, commands[-1]
            if encoding == 'mono8':
                assert debug_frames and debug_frames[-1].encoding == 'bgr8'
                assert len(debug_frames[-1].data) == debug_frames[-1].height*debug_frames[-1].step
            errors = [np.linalg.norm(value-truth[t]) for t, value in estimates.items() if t in truth]
            rmse = float(np.sqrt(np.mean(np.square(errors))))
            assert len(errors) > 30 and rmse < .2, (len(errors), rmse)
            for topic in ('/scan', '/mono_fixture/ground_truth', '/shuttle/ground_truth'):
                assert all(info.node_name != 'mono_chase' for info in node.get_subscriptions_info_by_topic(topic))
            service('mono_fixture/publish_images', False)
            spin(.8)
            assert not states[-1]['valid'] and states[-1]['state'] == 'observation_timeout'
            assert all(math.hypot(x, y) < 1e-9 for x, y in commands[-5:])
            print(json.dumps(dict(encoding=encoding, target_motion=motion, estimates=len(errors), position_rmse_m=rmse,
                                  final_target_distance_m=distance,
                                  last_processing_ms=states[-1]['processing_ms'])), flush=True)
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
        print('PASS:', encoding, '(approach, stop, loss, recovery, no LiDAR/truth input)', flush=True)


if __name__ == '__main__':
    rclpy.init()
    try:
        run('bgr8', True)
        run('mono8', False, motion='oscillate')
        print('Logs:', os.environ['ROS_LOG_DIR'])
    finally:
        rclpy.shutdown()
