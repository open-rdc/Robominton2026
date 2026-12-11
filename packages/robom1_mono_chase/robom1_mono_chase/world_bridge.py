"""ROS-side bridge: no YOLO/PyTorch imports. Publishes detections, never cmd_vel."""
import json
import math
import time
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class WorldBridge(Node):
    def __init__(self):
        super().__init__('world_detection_bridge')
        self.url = self.declare_parameter('api_url','http://127.0.0.1:8081').value.rstrip('/')
        period = float(self.declare_parameter('poll_period',.1).value)
        self.timeout = float(self.declare_parameter('http_timeout',.2).value)
        self.max_age = float(self.declare_parameter('max_age',.3).value)
        if not all(math.isfinite(v) and v > 0 for v in (period,self.timeout,self.max_age)):
            raise ValueError('Timings must be finite and positive')
        self.publisher = self.create_publisher(String,'perception/detections',10)
        self.create_service(SetBool,'perception/set_playing',self.set_playing)
        self.create_timer(period,self.poll)
        self.last_key = None
    def request(self,path,mode=None):
        payload = None if mode is None else json.dumps(dict(mode=mode)).encode()
        request = urllib.request.Request(self.url+path,data=payload,headers={'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=self.timeout) as response:
            return json.load(response)
    def set_playing(self,request,response):
        mode = 'playing' if request.data else 'standby'
        try:
            state = self.request('/api/v1/mode',mode)
            response.success = state['mode'] == mode
            response.message = 'Mode accepted: '+mode+'; wait for fresh detections.'
        except Exception as error:
            response.success,response.message = False,str(error)
        return response
    def poll(self):
        try:
            state = self.request('/api/v1/detections')
            stamp = state.get('captured_at_unix_s')
            age = None if stamp is None else time.time()-float(stamp)
            if not state.get('valid') or age is None or not math.isfinite(age) or not 0 <= age <= self.max_age:
                state.update(valid=False,detected=False,detections=[],reason='stale_or_invalid')
        except Exception as error:
            state = dict(valid=False,detected=False,detections=[],reason='api_unavailable',error=str(error))
        key = (state.get('sequence'),state.get('mode_revision'),state['valid'],state.get('reason'))
        if key != self.last_key:
            self.publisher.publish(String(data=json.dumps(state,allow_nan=False)))
            self.last_key = key


def main(args=None):
    rclpy.init(args=args)
    node = WorldBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
