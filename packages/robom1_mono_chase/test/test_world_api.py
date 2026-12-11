"""Verify mode changes and stale-result rejection without a GPU or webcam."""
import json
import threading
import time
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest
from robom1_mono_chase.world_api import ModeState, demo_frame, handler_for


def publish(state,token=None,mono=None):
    image,detections = demo_frame(['pillar','badminton shuttlecock'])
    return state.publish(token or state.token(),detections,image,time.time(),
                         time.monotonic() if mono is None else mono,1.)


def test_all_candidates_are_filtered_by_mode():
    state = ModeState()
    assert publish(state)
    result = state.snapshot()
    assert result['valid'] and len(result['detections']) == 2
    assert all(d['class_name'] == 'pillar' for d in result['detections'])
    state.set_mode('playing')
    assert not state.snapshot()['valid'] and not state.snapshot()['detections']
    assert publish(state)
    result = state.snapshot()
    assert len(result['detections']) == 1
    assert result['detections'][0]['class_name'] == 'badminton shuttlecock'
    assert 'position_m' not in result


def test_inflight_old_revision_and_old_capture_are_rejected():
    state = ModeState()
    old = state.token()
    earlier = time.monotonic()-1.
    state.set_mode('playing')
    assert not publish(state,old)
    assert not publish(state,mono=earlier)
    assert not state.snapshot()['valid']
    assert publish(state)
    revision = state.snapshot()['mode_revision']
    state.set_mode('playing')
    assert state.snapshot()['mode_revision'] == revision
    assert state.snapshot()['valid']


def test_staleness_and_missing_detections(monkeypatch):
    clock = [10.]
    monkeypatch.setattr(time,'monotonic',lambda:clock[0])
    state = ModeState()
    publish(state)
    clock[0] += .4
    assert not state.snapshot()['valid'] and not state.snapshot()['detections']
    image,_ = demo_frame(['pillar','badminton shuttlecock'])
    state.publish(state.token(),[],image,time.time(),clock[0],1.)
    assert state.snapshot()['valid'] and not state.snapshot()['detected']
    state.invalidate('camera_read_failed')
    assert not state.snapshot()['valid']
    with pytest.raises(ValueError):
        state.set_mode('invalid')


def test_http_mode_switch_and_invalid_request():
    state = ModeState()
    server = ThreadingHTTPServer(('127.0.0.1',0),handler_for(state))
    thread = threading.Thread(target=server.serve_forever,daemon=True)
    thread.start()
    base = 'http://127.0.0.1:'+str(server.server_port)
    try:
        request = Request(base+'/api/v1/mode',data=b'{"mode":"playing"}',headers={'Content-Type':'application/json'})
        with urlopen(request) as response:
            assert json.load(response)['mode'] == 'playing'
        assert publish(state)
        with urlopen(base+'/api/v1/detections') as response:
            assert json.load(response)['detections'][0]['class_name'] == 'badminton shuttlecock'
        with urlopen(base+'/image.jpg') as response:
            assert response.read().startswith(b'\xff\xd8')
        with pytest.raises(HTTPError) as error:
            urlopen(Request(base+'/api/v1/mode',data=b'{"mode":"invalid"}'))
        assert error.value.code == 400
        assert state.token()[0] == 'playing'
    finally:
        server.shutdown(); server.server_close(); thread.join()
