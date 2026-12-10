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


def run(wide, time_scale=1.):
    logfile = Path(os.environ['ROS_LOG_DIR'])/(('wide' if wide else 'horizontal')+str(time_scale)+'.log')
    with logfile.open('w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', '--noninteractive', 'robom1_mono_chase', 'sim.launch.py',
            'rviz:=false', 'motion:=throw', 'camera_pitch:='+('0.6' if wide else '0.0'),
            'camera_focal:='+('250.0' if time_scale < 1 else ('280.0' if wide else '500.0')),
            'throw_time_scale:='+str(time_scale)],
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        node = rclpy.create_node('mono_throw_check')
        received, commands, landing_distances = {}, [], []
        first_valid, first_move, processing, airborne_distances = [], [], [], []
        def on_throw(msg):
            state = json.loads(msg.data)
            received['throw'] = state
            if 0 <= state['elapsed_s'] < state['landing_time_s'] and 'odom' in received and 'truth' in received:
                base, ball = received['odom'].pose.pose.position, received['truth'].point
                airborne_distances.append(math.hypot(base.x-ball.x, base.y-ball.y))
            if state['landed'] and not landing_distances and 'odom' in received and 'truth' in received:
                base, ball = received['odom'].pose.pose.position, received['truth'].point
                landing_distances.append(math.hypot(base.x-ball.x, base.y-ball.y))
        def on_status(msg):
            status = json.loads(msg.data)
            received['status'] = status
            elapsed = received.get('throw', {}).get('elapsed_s', -1.)
            if elapsed >= 0 and status['valid']:
                processing.append(status['processing_ms'])
                if not first_valid:
                    first_valid.append(elapsed)
        def on_command(msg):
            speed = math.hypot(msg.linear.x, msg.linear.y)
            commands.append(speed)
            elapsed = received.get('throw', {}).get('elapsed_s', -1.)
            if elapsed >= 0 and speed > .01 and not first_move:
                first_move.append(elapsed)
        subscriptions = [
            node.create_subscription(Odometry, 'odom', lambda msg: received.update(odom=msg), 10),
            node.create_subscription(PointStamped, 'mono_fixture/ground_truth', lambda msg: received.update(truth=msg), 10),
            node.create_subscription(String, 'mono_fixture/throw_state', on_throw, 10),
            node.create_subscription(String, 'mono_chase/status', on_status, 10),
            node.create_subscription(Twist, 'cmd_vel', on_command, 10)]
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
                          time_scale=time_scale,
                          first_valid_after_throw_s=(first_valid[0] if first_valid else None),
                          first_command_after_throw_s=(first_move[0] if first_move else None),
                          median_processing_ms=(sorted(processing)[len(processing)//2] if processing else None),
                          min_airborne_horizontal_distance_m=min(airborne_distances),
                          ball_flight_s=received['throw']['landing_time_s'],
                          distance_at_landing_m=landing_distances[0],
                          final_distance_m=distance, status=received['status']['state'],
                          valid=received['status']['valid'])
            print(json.dumps(report), flush=True)
            if time_scale == 1.:
                assert landing_distances[0] > 1.
            else:
                assert .25 < landing_distances[0] < .65, report
                assert min(airborne_distances) < .65, report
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
        run(True, .15)
        print('Logs:', os.environ['ROS_LOG_DIR'])
    finally:
        rclpy.shutdown()
