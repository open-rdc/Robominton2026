#!/usr/bin/env python3
"""Compare loss with a horizontal camera against ground pursuit with a tilted wide view."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '90'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='mono-throw-')

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger


def run(wide):
    logfile = Path(os.environ['ROS_LOG_DIR'])/('wide.log' if wide else 'horizontal.log')
    with logfile.open('w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', '--noninteractive', 'robom1_mono_chase', 'sim.launch.py',
            'rviz:=false', 'motion:=throw', 'camera_pitch:='+('0.6' if wide else '0.0'),
            'camera_focal:='+('280.0' if wide else '500.0')],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = rclpy.create_node('mono_throw_check')
        received, commands, landing_distances = {}, [], []
        def on_throw(msg):
            state = json.loads(msg.data)
            received['throw'] = state
            if state['landed'] and not landing_distances and 'odom' in received and 'truth' in received:
                base, ball = received['odom'].pose.pose.position, received['truth'].point
                landing_distances.append(math.hypot(base.x-ball.x, base.y-ball.y))
        subscriptions = [
            node.create_subscription(Odometry, 'odom', lambda msg: received.update(odom=msg), 10),
            node.create_subscription(PointStamped, 'mono_fixture/ground_truth', lambda msg: received.update(truth=msg), 10),
            node.create_subscription(String, 'mono_fixture/throw_state', on_throw, 10),
            node.create_subscription(String, 'mono_chase/status', lambda msg: received.update(status=json.loads(msg.data)), 10),
            node.create_subscription(Twist, 'cmd_vel', lambda msg: commands.append(math.hypot(msg.linear.x, msg.linear.y)), 10)]
        def spin(duration):
            end = time.monotonic()+duration
            while time.monotonic() < end:
                assert process.poll() is None, logfile.read_text()
                rclpy.spin_once(node, timeout_sec=.02)
        try:
            spin(12. if wide else 7.)
            assert {'odom', 'truth', 'throw', 'status'} <= received.keys(), logfile.read_text()
            assert received['throw']['landed'] and landing_distances
            base, ball = received['odom'].pose.pose.position, received['truth'].point
            distance = math.hypot(base.x-ball.x, base.y-ball.y)
            report = dict(camera=('tilted_wide' if wide else 'horizontal_default'),
                          ball_flight_s=received['throw']['landing_time_s'],
                          distance_at_landing_m=landing_distances[0],
                          final_distance_m=distance, status=received['status']['state'],
                          valid=received['status']['valid'])
            print(json.dumps(report), flush=True)
            # This base is too slow to intercept the airborne ball in either case.
            assert landing_distances[0] > 1.
            if wide:
                assert .25 < distance < .65 and received['status']['valid'], report
                assert commands[-1] < .1, report
                client = node.create_client(Trigger, 'mono_fixture/throw')
                assert client.wait_for_service(timeout_sec=2.)
                future = client.call_async(Trigger.Request())
                spin(.2)
                assert future.done() and future.result().success
                assert received['throw']['elapsed_s'] < .5
            else:
                assert distance > 1. and not received['status']['valid'], report
                assert all(value < 1e-9 for value in commands[-5:]), report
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
            errors = logfile.read_text()
            assert 'Traceback' not in errors and 'process has died' not in errors, errors
        print('PASS: throw', wide, flush=True)


if __name__ == '__main__':
    rclpy.init()
    try:
        run(False)
        run(True)
        print('Logs:', os.environ['ROS_LOG_DIR'])
    finally:
        rclpy.shutdown()
