"""Shared renderer for the ROS fixture and offline recognition benchmark."""
import math
import cv2
import numpy as np


def render_ball_image(target,base,yaw,pitch,focal,diameter=.05,visible=True):
    c,s = math.cos(yaw),math.sin(yaw)
    rotation = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    camera = np.asarray(base)+rotation @ np.array([.12,0.,1.])
    cp,sp = math.cos(pitch),math.sin(pitch)
    mount = np.array([[cp,0.,sp],[0.,1.,0.],[-sp,0.,cp]])
    local = (rotation @ mount).T @ (np.asarray(target)-camera)
    width,height = 640,480
    image = np.full((height,width,3),(35,45,25),np.uint8)
    box = None
    if visible and local[0] > .05:
        u,v = width/2-focal*local[1]/local[0],height/2-focal*local[2]/local[0]
        radius = max(1,int(focal*diameter/(2*local[0])))
        if -radius <= u < width+radius and -radius <= v < height+radius:
            cx,cy = int(round(float(u))),int(round(float(v)))
            cv2.circle(image,(cx,cy),radius,(245,)*3,-1)
            box = [cx-radius,cy-radius,cx+radius+1,cy+radius+1]
    return image,dict(bbox_xyxy=box,optical_xyz_m=[float(-local[1]),float(-local[2]),float(local[0])],
                      fully_visible=box is not None and box[0]>0 and box[1]>0 and box[2]<width and box[3]<height)
