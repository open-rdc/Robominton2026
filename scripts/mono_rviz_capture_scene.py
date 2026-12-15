#!/usr/bin/env python3
"""RViz measurement markers and unmodified camera-topic frames for screenshots.

Ground truth is used only for visual evaluation, never for chase control.
Run in the SAME container as the sim. This node does not publish cmd_vel.
"""
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point,PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from visualization_msgs.msg import Marker,MarkerArray


class CaptureScene(Node):
    def __init__(self):
        super().__init__('mono_capture_scene')
        self.output=Path(self.declare_parameter('output','/ws/src/Robominton2026/benchmark_runs/rviz_capture').value)
        self.output.mkdir(parents=True,exist_ok=True)
        self.odom=self.truth=self.estimate=None
        self.status={};self.trace=[];self.frame_stamp=None
        self.publisher=self.create_publisher(MarkerArray,'mono_capture/markers',10)
        self.create_subscription(Odometry,'odom',self.on_odom,10)
        self.create_subscription(PointStamped,'mono_fixture/ground_truth',lambda m:setattr(self,'truth',m),10)
        self.create_subscription(PointStamped,'mono_chase/position',lambda m:setattr(self,'estimate',m),10)
        self.create_subscription(String,'mono_chase/status',lambda m:setattr(self,'status',json.loads(m.data)),10)
        self.create_subscription(Image,'mono_chase/debug_image',self.on_image,qos_profile_sensor_data)
        self.create_timer(.1,self.tick)
    def on_odom(self,msg):
        self.odom=msg
        p=msg.pose.pose.position
        point=Point(x=p.x,y=p.y,z=.025)
        if not self.trace or math.hypot(point.x-self.trace[-1].x,point.y-self.trace[-1].y)>.02:
            self.trace.append(point)
            self.trace=self.trace[-300:]
    def on_image(self,msg):
        if msg.encoding!='bgr8':
            return
        data=np.frombuffer(bytes(msg.data),np.uint8).reshape(msg.height,msg.step)
        image=data[:,:msg.width*3].reshape(msg.height,msg.width,3)
        temporary=self.output/'camera.tmp.png'
        cv2.imwrite(str(temporary),image)
        temporary.replace(self.output/'camera.png')
        self.frame_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    def marker(self,index,kind,color):
        m=Marker();m.header.frame_id='odom';m.header.stamp=self.get_clock().now().to_msg()
        m.ns='capture';m.id=index;m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.color.r,m.color.g,m.color.b,m.color.a=color
        return m
    def text(self,index,label,x,y,z,size=.12,color=(1.,1.,1.,1.)):
        m=self.marker(index,Marker.TEXT_VIEW_FACING,color)
        m.text=label;m.pose.position=Point(x=float(x),y=float(y),z=float(z));m.scale.z=size
        return m
    def tick(self):
        if self.odom is None or self.truth is None:
            return
        b=self.odom.pose.pose.position;t=self.truth.point
        distance=math.hypot(t.x-b.x,t.y-b.y)
        speed=math.hypot(self.odom.twist.twist.linear.x,self.odom.twist.twist.linear.y)
        line=self.marker(0,Marker.LINE_LIST,(1.,.82,.12,1.));line.scale.x=.018
        line.points=[Point(x=b.x,y=b.y,z=.035),Point(x=t.x,y=t.y,z=.035)]
        ring=self.marker(1,Marker.LINE_STRIP,(1.,.55,.1,1.));ring.scale.x=.012
        ring.points=[Point(x=t.x+.45*math.cos(i*2*math.pi/100),y=t.y+.45*math.sin(i*2*math.pi/100),z=.025) for i in range(101)]
        trail=self.marker(2,Marker.LINE_STRIP,(.2,.7,1.,1.));trail.scale.x=.025;trail.points=self.trace
        marks=[line,ring,trail,self.text(3,'XY_distance={:.2f}m'.format(distance),(b.x+t.x)/2,(b.y+t.y)/2-.28,.10,.13,(1.,.88,.2,1.)),
               self.text(4,'Ball_50mm',t.x,t.y+.15,t.z+.18,.11),
               self.text(5,'stop_radius=0.45m',t.x,t.y-.65,.03,.10,(1.,.6,.15,1.))]
        if self.estimate is not None:
            p=self.estimate.point
            estimate=self.marker(6,Marker.LINE_STRIP,(1.,.1,.9,1.));estimate.scale.x=.014
            estimate.points=[Point(x=p.x+.09*math.cos(i*2*math.pi/60),y=p.y+.09*math.sin(i*2*math.pi/60),z=.045) for i in range(61)]
            marks.extend([estimate,self.text(7,'estimate_XY',p.x,p.y+.19,.05,.095,(1.,.3,1.,1.))])
        self.publisher.publish(MarkerArray(markers=marks))
        stamp=self.get_clock().now().nanoseconds*1e-9
        data=dict(timestamp_unix_s=stamp,robot_xy_m=[b.x,b.y],ball_xyz_m=[t.x,t.y,t.z],
                  estimated_xyz_m=([self.estimate.point.x,self.estimate.point.y,self.estimate.point.z] if self.estimate else None),
                  horizontal_distance_m=distance,speed_mps=speed,status=self.status,camera_stamp_unix_s=self.frame_stamp)
        temporary=self.output/'state.tmp.json';temporary.write_text(json.dumps(data,indent=2));temporary.replace(self.output/'state.json')


def main():
    rclpy.init();node=CaptureScene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    main()
