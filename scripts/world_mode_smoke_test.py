#!/usr/bin/env python3
"""Real HTTP/ROS round trip with explicit synthetic detector, no model or USB."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '92'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='world-mode-')

import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool


def main():
    root = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix='world-bridge-') as directory:
        api_log = open(Path(directory)/'api.log','w')
        bridge_log = open(Path(directory)/'bridge.log','w')
        api = subprocess.Popen(['python3',str(root/'world_camera_api.py'),'--backend','demo','--port','8792'],
                               stdout=api_log,stderr=subprocess.STDOUT)
        bridge = subprocess.Popen(['ros2','run','robom1_mono_chase','world_detection_bridge','--ros-args',
                                   '-p','api_url:=http://127.0.0.1:8792'],stdout=bridge_log,stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node('world_mode_check')
        messages = []
        subscription = node.create_subscription(String,'perception/detections',lambda msg: messages.append(json.loads(msg.data)),10)
        client = node.create_client(SetBool,'perception/set_playing')
        def wait(predicate,seconds=6.):
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                assert bridge.poll() is None, Path(bridge_log.name).read_text()
                rclpy.spin_once(node,timeout_sec=.02)
                if predicate():
                    return
            raise AssertionError((messages[-5:],Path(api_log.name).read_text(),Path(bridge_log.name).read_text()))
        def set_mode(playing):
            assert client.wait_for_service(timeout_sec=3.)
            future = client.call_async(SetBool.Request(data=playing))
            wait(future.done)
            assert future.result().success, future.result().message
        try:
            wait(lambda: messages and messages[-1]['valid'] and messages[-1]['mode']=='standby')
            assert len(messages[-1]['detections']) == 2
            set_mode(True)
            wait(lambda: messages and messages[-1]['valid'] and messages[-1]['mode']=='playing')
            assert len(messages[-1]['detections']) == 1
            assert messages[-1]['detections'][0]['class_name'] == 'badminton shuttlecock'
            assert messages[-1]['mode_revision'] == 1
            set_mode(False)
            wait(lambda: messages[-1]['valid'] and messages[-1]['mode']=='standby' and messages[-1]['mode_revision']==2)
            assert len(messages[-1]['detections']) == 2
            api.terminate(); api.wait(timeout=5.)
            wait(lambda: not messages[-1]['valid'] and messages[-1]['reason']=='api_unavailable')
            assert not messages[-1]['detections']
            print('PASS: ROS service -> HTTP mode -> filtered candidates -> ROS; disconnect invalidates results',flush=True)
        finally:
            node.destroy_node(); del subscription; rclpy.shutdown()
            for process in (api,bridge):
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=8.)
                    except subprocess.TimeoutExpired:
                        process.kill(); process.wait()
            api_log.close(); bridge_log.close()


if __name__ == '__main__':
    main()
