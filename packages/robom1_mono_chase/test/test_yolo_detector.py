"""Test YOLO geometry and API without requiring the optional ONNX runtime."""
import numpy as np
import pytest

from robom1_mono_chase.yolo_detector import decode, letterbox
from robom1_mono_chase.camera_api import BallCamera
from robom1_mono_chase.core import Ball


def raw():
    output = np.zeros((1,5,100),np.float32)
    output[0,:,0] = [320,320,40,40,.9]
    output[0,:,1] = [321,321,40,40,.8]
    return output


def test_letterbox_and_inverse_boxes_with_nms():
    tensor,scale,left,top = letterbox(np.zeros((720,1280,3),np.uint8),(640,640))
    assert tensor.shape == (1,3,640,640) and tensor.dtype == np.float32
    assert scale == .5 and left == 0 and top == 140
    candidates = decode(raw(), (720,1280,3),scale,left,top,[0])
    assert len(candidates) == 1
    ball = candidates[0]['ball']
    assert ball.u == 640 and ball.v == 360 and ball.diameter == 80


def test_clipped_low_confidence_bad_shapes_and_class_filters():
    output = raw()
    output[0,0,:2] = 5
    assert not decode(output,(640,640),1,0,0,[0])
    output = raw(); output[0,4,:] = .1
    assert not decode(output,(640,640),1,0,0,[0])
    with pytest.raises(ValueError):
        decode(np.zeros((1,100,6)),(640,640),1,0,0,[0])
    with pytest.raises(ValueError):
        decode(raw(),(640,640),1,0,0,[32])
    output = raw(); output[0,0,:2] = float('nan')
    assert not decode(output,(640,640),1,0,0,[0])


def test_injected_yolo_detector_preserves_distance_contract_and_freshness(monkeypatch):
    import time
    clock = [10.]
    monkeypatch.setattr(time,'monotonic',lambda:clock[0])
    calibration = dict(width=640,height=480,k=np.array([[500.,0,320],[0,500.,240],[0,0,1]]),
                       d=np.zeros(5),model='plumb_bob',kind='test')
    def detector(image,previous):
        return Ball(320,240,25), dict(backend='yolo_onnx',confidence=.9,bbox_xyxy=[307.5,227.5,332.5,252.5])
    camera = BallCamera(calibration,detector=detector,required=1)
    camera.process(np.zeros((480,640,3),np.uint8),capture_monotonic=9.9)
    assert camera.snapshot()['valid'] and abs(camera.snapshot()['depth_m']-1.) < 1e-10
    assert camera.snapshot()['detector']['confidence'] == .9
    camera.process(np.zeros((480,640,3),np.uint8),capture_monotonic=9.)
    assert not camera.snapshot()['valid']
    assert camera.snapshot()['position_m'] is None
