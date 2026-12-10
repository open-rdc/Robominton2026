"""Real-camera API contract using synthetic images; no USB hardware required."""
import json
import threading
import time
from http.server import ThreadingHTTPServer
from urllib.request import urlopen

import cv2
import numpy as np
import pytest
import yaml

from robom1_mono_chase.camera_api import BallCamera, handler_for, load_calibration


def calibration():
    return dict(width=640, height=480, k=np.array([[500., 0, 320], [0, 500., 240], [0, 0, 1]]),
                d=np.zeros(5), model='plumb_bob', kind='test_calibration')


def frame(x=320):
    image = np.zeros((480, 640, 3), np.uint8)
    cv2.circle(image, (x, 240), 12, (245,)*3, -1)
    return image


def test_metric_coordinates_confirmation_and_loss():
    camera = BallCamera(calibration())
    camera.process(frame(400))
    assert not camera.snapshot()['valid']
    camera.process(frame(400))
    camera.process(frame(400))
    state = camera.snapshot()
    assert state['valid'] and state['position_m']['x'] > 0
    assert state['position_m']['y'] == 0
    assert abs(state['depth_m']-1.) < .01
    assert state['range_m'] > state['depth_m']
    camera.process(np.zeros((480, 640, 3), np.uint8))
    state = camera.snapshot()
    assert not state['valid'] and state['position_m'] is None and state['range_m'] is None


def test_stale_and_reconfirmation(monkeypatch):
    clock = [10.]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    camera = BallCamera(calibration())
    for _ in range(3):
        camera.process(frame())
    clock[0] += .4
    assert camera.snapshot()['reason'] == 'frame_timeout'
    assert camera.snapshot()['position_m'] is None
    camera.process(frame())
    assert camera.snapshot()['reason'] == 'confirming'
    camera.process(np.zeros((240, 320, 3), np.uint8))
    assert camera.snapshot()['reason'] == 'resolution_mismatch'


def test_preview_never_invents_metric_distance():
    camera = BallCamera(dict(width=640, height=480, kind='uncalibrated'))
    for _ in range(4):
        camera.process(frame())
    result = camera.snapshot()
    assert result['reason'] == 'calibration_required' and result['detection']
    assert result['position_m'] is None and result['range_m'] is None
    assert camera.jpeg().startswith(b'\xff\xd8')


def test_http_json_image_and_no_motion_endpoint():
    camera = BallCamera(calibration(), required=1)
    camera.process(frame())
    server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(camera))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = 'http://127.0.0.1:'+str(server.server_port)
    try:
        with urlopen(base+'/api/v1/ball') as response:
            result = json.load(response)
            assert result['valid'] and result['frame_id'] == 'camera_optical_frame'
        with urlopen(base+'/image.jpg') as response:
            assert response.headers['Content-Type'] == 'image/jpeg'
            assert response.read().startswith(b'\xff\xd8')
        from urllib.error import HTTPError
        with pytest.raises(HTTPError) as error:
            urlopen(base+'/cmd_vel')
        assert error.value.code == 404
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


def test_calibration_loader_and_invalid_parameters(tmp_path):
    data = dict(image_width=640, image_height=480, distortion_model='plumb_bob',
                camera_matrix=dict(data=calibration()['k'].flatten().tolist()),
                distortion_coefficients=dict(data=[0.]*5), calibration_type='single_distance_approx')
    filename = tmp_path/'camera.yaml'
    filename.write_text(yaml.safe_dump(data))
    assert load_calibration(filename)['kind'] == 'single_distance_approx'
    data['camera_matrix']['data'][0] = float('nan')
    filename.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_calibration(filename)
    with pytest.raises(ValueError):
        BallCamera(calibration(), diameter=0.)


def test_known_distance_setup_produces_loadable_calibration(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import robom1_mono_chase.camera_api as api
    class Capture:
        def read(self):
            return True, frame()
        def release(self):
            pass
    monkeypatch.setattr(api, 'open_camera', lambda *args: Capture())
    args = SimpleNamespace(output=str(tmp_path/'rough.yaml'), calibrate_distance=1.,
                           width=640, height=480, color='white', threshold=180, diameter=.05)
    api.quick_calibrate(args)
    camera = BallCamera(load_calibration(args.output), required=1)
    camera.process(frame())
    assert abs(camera.snapshot()['depth_m']-1.) < 1e-10
    assert camera.snapshot()['calibration_kind'] == 'single_distance_approx'
    camera.invalidate('camera_read_failed')
    assert camera.snapshot()['position_m'] is None
    with pytest.raises(ValueError):
        api.quick_calibrate(args)
