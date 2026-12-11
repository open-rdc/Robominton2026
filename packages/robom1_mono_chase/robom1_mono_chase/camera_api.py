"""Standalone V4L2 ball detector and read-only HTTP API. No ROS required."""
import argparse
import json
import math
from pathlib import Path
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import yaml

from .core import detect_ball, locate_ball


def load_calibration(filename):
    data = yaml.safe_load(Path(filename).read_text())
    width, height = int(data['image_width']), int(data['image_height'])
    k = np.asarray(data['camera_matrix']['data'], float).reshape(3, 3)
    d = np.asarray(data['distortion_coefficients']['data'], float)
    model = data['distortion_model']
    if width <= 0 or height <= 0 or k[0, 0] <= 0 or k[1, 1] <= 0:
        raise ValueError('Invalid calibration dimensions/focal length')
    # Exercise the same validation and distortion path as the runtime estimator.
    from .core import Ball
    locate_ball(Ball(width/2, height/2, 20), k, d, model)
    return dict(width=width, height=height, k=k, d=d, model=model,
                kind=data.get('calibration_type', 'camera_calibration_file'))


class BallCamera:
    """Reusable Python interface. snapshot() never returns an old position as valid."""
    def __init__(self, calibration, diameter=.05, color='white', threshold=180,
                 stale_after=.3, required=3, detector=None):
        if not math.isfinite(diameter) or diameter <= 0 or not 0 <= threshold <= 255:
            raise ValueError('Invalid diameter/threshold')
        if not math.isfinite(stale_after) or stale_after <= 0 or required < 1:
            raise ValueError('Invalid freshness/observation settings')
        self.calibration, self.diameter, self.color = calibration, diameter, color
        self.threshold, self.stale_after, self.required = threshold, stale_after, required
        self.detector = detector
        self.lock = threading.Lock()
        self.previous = None
        self.consecutive = self.sequence = 0
        self.last_frame = None
        self.last_monotonic = self.previous_capture = None
        self.result = dict(valid=False, reason='waiting_for_frame', position_m=None,
                           range_m=None, depth_m=None, detection=None)
        self.frame = None

    def process(self, image, capture_time=None, capture_monotonic=None, source_fps=None):
        started = time.perf_counter()
        mono = time.monotonic() if capture_monotonic is None else capture_monotonic
        capture_time = time.time() if capture_time is None else capture_time
        c = self.calibration
        if image.shape[:2] != (c['height'], c['width']):
            self.invalidate('resolution_mismatch')
            return
        if self.last_monotonic is not None and mono-self.last_monotonic > self.stale_after:
            self.consecutive, self.previous = 0, None
        metadata = dict(backend='opencv_threshold', diameter_method='contour_pixel_coverage')
        if self.detector is None:
            ball = detect_ball(image, self.previous, max_diameter=max(image.shape[:2]),
                               color=self.color, threshold=self.threshold)
        else:
            ball, metadata = self.detector(image, self.previous)
        self.previous = ball
        self.consecutive = self.consecutive+1 if ball else 0
        position = None
        reason = 'not_detected'
        if ball and c['kind'] == 'uncalibrated':
            reason = 'calibration_required'
        elif ball:
            try:
                xyz = locate_ball(ball, c['k'], c['d'], c['model'], self.diameter)
                if np.all(np.isfinite(xyz)) and xyz[2] > 0:
                    if self.consecutive >= self.required:
                        position = dict(zip(('x', 'y', 'z'), map(float, xyz)))
                        reason = 'detected'
                    else:
                        reason = 'confirming'
                else:
                    reason = 'invalid_geometry'
            except (ValueError, cv2.error):
                reason = 'invalid_geometry'
        fps = None
        if self.previous_capture is not None and capture_time > self.previous_capture:
            fps = 1/(capture_time-self.previous_capture)
        self.previous_capture = capture_time
        self.sequence += 1
        result = dict(valid=position is not None, reason=reason, frame_id='camera_optical_frame',
                      sequence=self.sequence, captured_at_unix_s=capture_time,
                      timestamp_source='host_read_completion',
                      position_m=position, depth_m=(position['z'] if position else None),
                      range_m=(float(np.linalg.norm(list(position.values()))) if position else None),
                      detection=(dict(u_px=ball.u, v_px=ball.v, diameter_px=ball.diameter) if ball else None),
                      processing_ms=(time.perf_counter()-started)*1000,
                      capture_fps=(source_fps if source_fps is not None else fps), processed_fps=fps,
                      ball_diameter_m=self.diameter, calibration_kind=c['kind'], detector=metadata)
        with self.lock:
            self.result, self.last_monotonic, self.frame = result, mono, image

    def invalidate(self, reason):
        self.previous, self.consecutive = None, 0
        with self.lock:
            self.result = dict(self.result, valid=False, reason=reason,
                               position_m=None, range_m=None, depth_m=None, detection=None)

    def snapshot(self):
        with self.lock:
            result = dict(self.result)
            age = None if self.last_monotonic is None else time.monotonic()-self.last_monotonic
        result['age_s'] = age
        if age is not None and age > self.stale_after:
            result.update(valid=False, reason='frame_timeout', position_m=None,
                          range_m=None, depth_m=None, detection=None)
        return result

    def jpeg(self):
        with self.lock:
            image = None if self.frame is None else self.frame.copy()
        if image is None:
            return None
        result = self.snapshot()
        ball = result.get('detection')
        if ball:
            bbox = result.get('detector', {}).get('bbox_xyxy')
            if bbox:
                cv2.rectangle(image, (round(bbox[0]),round(bbox[1])), (round(bbox[2]),round(bbox[3])), (0,255,0), 2)
            cv2.circle(image, (round(ball['u_px']), round(ball['v_px'])),
                       round(ball['diameter_px']/2), (0, 255, 0), 2)
        text = result['reason']
        if result['valid']:
            text = 'Range {:.3f} m / Depth {:.3f} m'.format(result['range_m'], result['depth_m'])
        cv2.putText(image, text, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 255), 2)
        ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 75])
        return encoded.tobytes() if ok else None


PAGE = b"""<!doctype html><meta charset=utf-8><title>Robominton ball camera</title>
<style>body{font:18px sans-serif;max-width:1000px;margin:24px auto;background:#17212b;color:white}
img{max-width:100%}pre{white-space:pre-wrap}</style>
<h1>Ball camera</h1><p>Camera coordinates: X right / Y down / Z forward. Units: metres.</p>
<p>single_distance_approx = rough calibration; not a lens distortion calibration.</p>
<img id=view><pre id=data>Waiting...</pre>
<script>async function refresh(){try{let r=await fetch('/api/v1/ball',{cache:'no-store'});
let d=await r.json();document.getElementById('data').textContent=JSON.stringify(d,null,2);
let blob=await(await fetch('/image.jpg',{cache:'no-store'})).blob();let u=URL.createObjectURL(blob);
let im=document.getElementById('view');let old=im.src;im.src=u;if(old.startsWith('blob:'))URL.revokeObjectURL(old);
}catch(e){document.getElementById('data').textContent='Disconnected: '+e;}
setTimeout(refresh,200);}refresh();</script>"""


def handler_for(camera):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                body, kind, code = PAGE, 'text/html; charset=utf-8', 200
            elif path in ('/api/v1/ball', '/health'):
                state = camera.snapshot()
                body = json.dumps(state, allow_nan=False).encode()
                kind = 'application/json'
                code = 200 if path != '/health' or state.get('age_s') is not None and state['age_s'] < camera.stale_after else 503
            elif path == '/image.jpg':
                body, kind = camera.jpeg(), 'image/jpeg'
                code = 200 if body else 503
                body = body or b'No frame'
            else:
                body, kind, code = b'Not found', 'text/plain', 404
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass
    return Handler


def open_camera(args, width, height):
    capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    capture.set(cv2.CAP_PROP_FPS, args.fps)
    capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not capture.isOpened():
        raise RuntimeError('Cannot open '+args.device)
    return capture


def quick_calibrate(args, detector=None):
    if not args.output or not math.isfinite(args.calibrate_distance) or args.calibrate_distance <= 0:
        raise ValueError('--output and a positive --calibrate-distance are required')
    destination = Path(args.output)
    if destination.exists():
        raise ValueError('Output exists; choose a new filename')
    capture = open_camera(args, args.width, args.height)
    samples = []
    deadline = time.monotonic()+30
    print('Hold the 50mm (or --diameter) ball STILL at the IMAGE CENTRE at the measured distance.', flush=True)
    try:
        while len(samples) < 45 and time.monotonic() < deadline:
            ok, image = capture.read()
            if not ok:
                continue
            if image.shape[:2] != (args.height, args.width):
                raise ValueError('Requested resolution not delivered')
            ball = (detect_ball(image, color=args.color, threshold=args.threshold,
                                max_diameter=max(args.width, args.height)) if detector is None
                    else detector(image)[0])
            if ball and abs(ball.u-args.width/2) < args.width*.12 and abs(ball.v-args.height/2) < args.height*.12:
                samples.append(ball.diameter)
        if len(samples) < 45 or np.std(samples)/np.mean(samples) > .1:
            raise RuntimeError('Not enough stable central detections; check light/background/distance')
    finally:
        capture.release()
    focal = float(np.median(samples))*args.calibrate_distance/args.diameter
    k = [focal, 0., args.width/2, 0., focal, args.height/2, 0., 0., 1.]
    data = dict(image_width=args.width, image_height=args.height,
                camera_name='single_distance_approx', calibration_type='single_distance_approx',
                calibration_distance_m=args.calibrate_distance, ball_diameter_m=args.diameter, detector_backend=getattr(args,'detector','opencv'),
                distortion_model='plumb_bob', camera_matrix=dict(rows=3, cols=3, data=k),
                distortion_coefficients=dict(rows=1, cols=5, data=[0.]*5),
                rectification_matrix=dict(rows=3, cols=3, data=[1.,0.,0.,0.,1.,0.,0.,0.,1.]),
                projection_matrix=dict(rows=3, cols=4, data=[focal,0.,args.width/2,0.,0.,focal,args.height/2,0.,0.,0.,1.,0.]))
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('x') as stream:
        yaml.safe_dump(data, stream)
    print('Saved ROUGH calibration:', destination, 'focal_px=', focal)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--detector', choices=['opencv','yolo'], default='opencv')
    parser.add_argument('--model', default='models/tennis_ball.onnx')
    parser.add_argument('--yolo-confidence', type=float, default=.25)
    parser.add_argument('--yolo-classes', help='Comma-separated IDs. Default: named ball classes from metadata')
    parser.add_argument('--inference-device', choices=['cpu','cuda'], default='cpu')
    parser.add_argument('--yolo-imgsz', type=int, default=640)
    parser.add_argument('--yolo-threads', type=int, default=2)
    parser.add_argument('--stale-after', type=float, default=.3)
    parser.add_argument('--device', default='/dev/video0')
    parser.add_argument('--calibration')
    parser.add_argument('--preview-only', action='store_true', help='Show detections without distance before calibration')
    parser.add_argument('--diameter', type=float, default=.05)
    parser.add_argument('--color', choices=['white', 'orange'], default='white')
    parser.add_argument('--threshold', type=int, default=180)
    parser.add_argument('--fps', type=float, default=30.)
    parser.add_argument('--fourcc', choices=['MJPG', 'YUYV'], default='MJPG')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--calibrate-distance', type=float, help='Rough focal calibration: measured axial metres from lens to ball centre')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--output')
    args = parser.parse_args(argv)
    if not math.isfinite(args.fps) or args.fps <= 0 or not math.isfinite(args.diameter) or args.diameter <= 0:
        parser.error('fps and diameter must be finite and positive')
    if args.width <= 0 or args.height <= 0 or not 0 <= args.threshold <= 255:
        parser.error('Invalid resolution or threshold')
    cv2.setNumThreads(1)
    detector = None
    if args.detector == 'yolo':
        from .yolo_detector import YoloDetector
        classes = None if args.yolo_classes is None else [int(v) for v in args.yolo_classes.split(',')]
        detector = YoloDetector(args.model, args.yolo_confidence, classes, args.inference_device, args.yolo_threads, args.yolo_imgsz)
    if args.calibrate_distance is not None:
        quick_calibrate(args, detector)
        return
    if not args.calibration and not args.preview_only:
        parser.error('--calibration is required (or use --calibrate-distance first)')
    calibration = (dict(width=args.width, height=args.height, kind='uncalibrated')
                   if args.preview_only else load_calibration(args.calibration))
    camera = BallCamera(calibration, args.diameter, args.color, args.threshold,
                        stale_after=args.stale_after, detector=detector)
    capture = open_camera(args, calibration['width'], calibration['height'])
    stop = threading.Event()
    condition = threading.Condition()
    latest = [None]
    def capture_worker():
        sequence = 0
        previous_read = None
        try:
            while not stop.is_set():
                ok, image = capture.read()
                if not ok:
                    camera.invalidate('camera_read_failed')
                    with condition:
                        latest[0] = None
                    stop.wait(.05)
                    continue
                sequence += 1
                read_time = time.monotonic()
                source_fps = None if previous_read is None else 1/max(read_time-previous_read,1e-9)
                previous_read = read_time
                packet = (sequence, image, time.time(), read_time, source_fps)
                with condition:
                    latest[0] = packet
                    condition.notify()
        except Exception as error:
            camera.invalidate('capture_error: '+str(error))
        finally:
            stop.set()
            with condition:
                condition.notify_all()
            capture.release()
    def worker():
        previous_sequence = None
        try:
            while not stop.is_set():
                with condition:
                    condition.wait_for(lambda: stop.is_set() or latest[0] is not None and latest[0][0] != previous_sequence, timeout=.2)
                    packet = latest[0]
                if packet is None or packet[0] == previous_sequence:
                    continue
                previous_sequence, image, stamp, monotonic_stamp, source_fps = packet
                camera.process(image, stamp, monotonic_stamp, source_fps)
        except Exception as error:
            camera.invalidate('inference_error: '+str(error))
            stop.set()
    server = None
    thread = capture_thread = None
    try:
        server = ThreadingHTTPServer((args.host, args.port), handler_for(camera))
        server.daemon_threads = True
        capture_thread = threading.Thread(target=capture_worker, daemon=True)
        capture_thread.start()
        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        print('Open http://{}:{} / calibration={}'.format(args.host, args.port, calibration['kind']), flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if server:
            server.server_close()
        with condition:
            condition.notify_all()
        if thread is not None:
            thread.join(timeout=1.)
        if capture_thread is not None:
            capture_thread.join(timeout=1.)
        else:
            capture.release()


if __name__ == '__main__':
    main()
