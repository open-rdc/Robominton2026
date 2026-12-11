"""Mode-selectable YOLO-World detections API. No ROS or distance estimation."""
import argparse
import json
import math
from pathlib import Path
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from .camera_api import open_camera


class ModeState:
    def __init__(self, standby_label='pillar', play_label='badminton shuttlecock', max_age=.3, backend='yolo_world'):
        if standby_label == play_label or not standby_label.strip() or not play_label.strip():
            raise ValueError('Provide two distinct nonempty labels')
        if not math.isfinite(max_age) or max_age <= 0:
            raise ValueError('max_age must be finite and positive')
        self.labels = dict(standby=[standby_label], playing=[play_label])
        self.max_age, self.backend = max_age, backend
        self.lock = threading.Lock()
        self.mode, self.revision, self.sequence = 'standby', 0, 0
        self.result, self.image, self.captured_mono = None, None, None
        self.reason = 'waiting_for_frame'
        self.changed_at = 0.

    def token(self):
        with self.lock:
            return self.mode, self.revision

    def set_mode(self, mode):
        if mode not in self.labels:
            raise ValueError('mode must be standby or playing')
        with self.lock:
            if self.mode != mode:
                self.mode, self.revision = mode, self.revision+1
                self.result, self.image, self.captured_mono = None, None, None
                self.reason = 'mode_changed'
                self.changed_at = time.monotonic()
        return self.snapshot()

    def invalidate(self, reason):
        with self.lock:
            self.result, self.image, self.captured_mono = None, None, None
            self.reason = reason

    def publish(self, token, detections, image, stamp, monotonic_stamp, processing_ms):
        mode, revision = token
        accepted = []
        height, width = image.shape[:2]
        for detection in detections:
            if detection['class_name'] not in self.labels[mode]:
                continue
            box = list(map(float,detection['bbox_xyxy']))
            score = float(detection['confidence'])
            if len(box) != 4 or not all(math.isfinite(v) for v in box+[score]):
                continue
            x1,y1,x2,y2 = box
            if not 0 <= x1 < x2 <= width or not 0 <= y1 < y2 <= height or not 0 <= score <= 1:
                continue
            accepted.append(dict(class_name=detection['class_name'],confidence=score,bbox_xyxy=box))
        with self.lock:
            if token != (self.mode,self.revision) or monotonic_stamp < self.changed_at:
                return False  # A result from before a mode change is never published.
            self.sequence += 1
            self.result = dict(sequence=self.sequence,captured_at_unix_s=stamp,
                               timestamp_source='host_read_completion', image_width=width,image_height=height,
                               frame_id='camera_optical_frame',processing_ms=processing_ms,detections=accepted)
            self.image, self.captured_mono, self.reason = image, monotonic_stamp, 'ok'
        return True

    def snapshot(self):
        with self.lock:
            data = dict(self.result) if self.result else dict(sequence=None,captured_at_unix_s=None,detections=[])
            age = None if self.captured_mono is None else max(0.,time.monotonic()-self.captured_mono)
            valid = self.result is not None and age <= self.max_age
            reason = self.reason if valid or age is None else 'frame_timeout'
            if not valid:
                data['detections'] = []
            data.update(mode=self.mode,mode_revision=self.revision,target_labels=self.labels[self.mode],
                        valid=valid,detected=bool(data['detections']),age_s=age,reason=reason,backend=self.backend)
        return data

    def jpeg(self):
        # Copy the image and matching result together to avoid mixed-frame overlays.
        with self.lock:
            image = None if self.image is None else self.image.copy()
            detections = list(self.result['detections']) if self.result else []
            mode, captured = self.mode, self.captured_mono
        if image is None:
            image = np.zeros((360,640,3),np.uint8)
        if captured is None or time.monotonic()-captured > self.max_age:
            detections = []
        for detection in detections:
            x1,y1,x2,y2 = map(round,detection['bbox_xyxy'])
            cv2.rectangle(image,(x1,y1),(x2,y2),(0,255,0),2)
            cv2.putText(image,'{} {:.2f}'.format(detection['class_name'],detection['confidence']),
                        (x1,max(20,y1-8)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),1)
        cv2.putText(image,mode+' / '+self.backend,(12,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),2)
        ok, encoded = cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
        return encoded.tobytes() if ok else b''


PAGE = b"""<!doctype html><meta charset=utf-8><title>Recognition mode</title>
<style>body{font:18px sans-serif;background:#17212b;color:white;max-width:1000px;margin:24px auto}
button{font:inherit;padding:12px;margin:8px}img{max-width:100%}pre{white-space:pre-wrap}</style>
<h1>Recognition mode</h1><p>Standby: pillars / Playing: shuttlecock. Detections only; no robot motion.</p>
<button onclick="mode('standby')">Standby: pillars</button>
<button onclick="mode('playing')">Playing: shuttlecock</button><p id=error></p><img id=view><pre id=data></pre>
<script>async function mode(m){try{let r=await fetch('/api/v1/mode',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:m})});
if(!r.ok)throw Error(await r.text());document.getElementById('error').textContent='';}catch(e){document.getElementById('error').textContent=e;}}
async function refresh(){try{let d=await(await fetch('/api/v1/detections')).json();document.getElementById('data').textContent=JSON.stringify(d,null,2);
let b=await(await fetch('/image.jpg')).blob();let im=document.getElementById('view');let old=im.src;im.src=URL.createObjectURL(b);if(old.startsWith('blob:'))URL.revokeObjectURL(old);
}catch(e){document.getElementById('data').textContent='Disconnected: '+e;}setTimeout(refresh,200);}refresh();</script>"""


def handler_for(state):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):
            pass
        def send(self,code,body,kind='application/json'):
            if isinstance(body,dict):
                body = json.dumps(body,allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):
                pass
        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                self.send(200,PAGE,'text/html; charset=utf-8')
            elif path in ('/api/v1/detections','/api/v1/mode'):
                self.send(200,state.snapshot())
            elif path == '/image.jpg':
                self.send(200,state.jpeg(),'image/jpeg')
            else:
                self.send(404,dict(error='not_found'))
        def do_POST(self):
            if self.path != '/api/v1/mode':
                self.send(404,dict(error='not_found')); return
            try:
                length = int(self.headers.get('Content-Length','0'))
                if not 0 < length <= 1024:
                    raise ValueError('Invalid request size')
                data = json.loads(self.rfile.read(length))
                if not isinstance(data,dict) or not isinstance(data.get('mode'),str):
                    raise ValueError('Expected JSON object with mode string')
                response = state.set_mode(data['mode'])
            except (ValueError,TypeError) as error:
                self.send(400,dict(error=str(error))); return
            self.send(200,response)
    return Handler


class UltralyticsWorld:
    def __init__(self,args,labels):
        if not Path(args.model).is_file():
            raise ValueError('Set --model to the existing local YOLO-World .pt file')
        from ultralytics import YOLOWorld
        self.model = YOLOWorld(args.model)
        # Configure both labels once. Mode changes filter outputs, avoiding a
        # concurrent prompt/model mutation while an inference is in flight.
        self.model.set_classes(labels)
        self.args, self.labels = args, labels
    def __call__(self,image):
        results = self.model.predict(image,conf=self.args.confidence,imgsz=self.args.imgsz,
                                     device=self.args.inference_device,verbose=False)
        detections = []
        for result in results:
            for box in result.boxes:
                index = int(box.cls[0].item())
                if 0 <= index < len(self.labels):
                    detections.append(dict(class_name=self.labels[index],confidence=float(box.conf[0].item()),
                                           bbox_xyxy=box.xyxy[0].cpu().tolist()))
        return detections


def demo_frame(labels):
    image = np.zeros((480,640,3),np.uint8)
    detections = [dict(class_name=labels[0],confidence=.95,bbox_xyxy=[90,80,120,410]),
                  dict(class_name=labels[0],confidence=.9,bbox_xyxy=[490,80,520,410]),
                  dict(class_name=labels[1],confidence=.85,bbox_xyxy=[300,170,330,200])]
    for index,d in enumerate(detections):
        x1,y1,x2,y2 = map(int,d['bbox_xyxy'])
        cv2.rectangle(image,(x1,y1),(x2,y2),(180,180,180) if index < 2 else (255,255,255),-1)
    return image,detections


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend',choices=['ultralytics','demo'],default='ultralytics')
    parser.add_argument('--model',default='models/yolov8s-worldv2.pt')
    parser.add_argument('--standby-label',default='pillar')
    parser.add_argument('--play-label',default='badminton shuttlecock')
    parser.add_argument('--inference-device',default='cpu',help='Ultralytics device: cpu or 0 for GPU')
    parser.add_argument('--confidence',type=float,default=.25)
    parser.add_argument('--imgsz',type=int,default=640)
    parser.add_argument('--max-age',type=float,default=.3)
    parser.add_argument('--device',default='/dev/video0')
    parser.add_argument('--width',type=int,default=1280)
    parser.add_argument('--height',type=int,default=720)
    parser.add_argument('--fps',type=float,default=30.)
    parser.add_argument('--fourcc',choices=['MJPG','YUYV'],default='MJPG')
    parser.add_argument('--host',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8081)
    args = parser.parse_args(argv)
    if args.width <= 0 or args.height <= 0 or not math.isfinite(args.fps) or args.fps <= 0:
        parser.error('Invalid camera settings')
    if not math.isfinite(args.confidence) or not 0 < args.confidence < 1 or args.imgsz <= 0:
        parser.error('Invalid inference settings')
    cv2.setNumThreads(1)
    state = ModeState(args.standby_label,args.play_label,args.max_age,args.backend)
    labels = [args.standby_label,args.play_label]
    detector = None if args.backend == 'demo' else UltralyticsWorld(args,labels)
    stop,condition = threading.Event(),threading.Condition()
    latest = [None]
    capture = None
    def capture_worker():
        sequence = 0
        try:
            while not stop.is_set():
                ok,image = capture.read()
                if not ok:
                    with condition:
                        latest[0] = None
                    state.invalidate('camera_read_failed'); stop.wait(.05); continue
                sequence += 1
                with condition:
                    latest[0] = (sequence,image,time.time(),time.monotonic())
                    condition.notify()
        except Exception as error:
            state.invalidate('capture_error: '+str(error)); stop.set()
        finally:
            with condition:
                condition.notify_all()
            capture.release()
    def worker():
        last = None
        try:
            while not stop.is_set():
                if detector is None:
                    token = state.token()
                    image,detections = demo_frame(labels)
                    state.publish(token,detections,image,time.time(),time.monotonic(),0.)
                    stop.wait(.05); continue
                with condition:
                    condition.wait_for(lambda: stop.is_set() or latest[0] is not None and latest[0][0] != last,timeout=.2)
                    packet = latest[0]
                if stop.is_set() or packet is None or packet[0] == last:
                    continue
                last,image,stamp,mono = packet
                token = state.token()
                started = time.perf_counter()
                detections = detector(image)
                state.publish(token,detections,image,stamp,mono,(time.perf_counter()-started)*1000)
        except Exception as error:
            state.invalidate('inference_error: '+str(error)); stop.set()
    server = ThreadingHTTPServer((args.host,args.port),handler_for(state))
    server.daemon_threads = True
    threads = []
    try:
        if detector is not None:
            capture = open_camera(args,args.width,args.height)
            threads.append(threading.Thread(target=capture_worker,daemon=True))
        threads.append(threading.Thread(target=worker,daemon=True))
        for thread in threads:
            thread.start()
        print('Mode API: http://{}:{} / backend={}'.format(args.host,args.port,args.backend),flush=True)
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        with condition:
            condition.notify_all()
        server.server_close()
        for thread in threads:
            thread.join(timeout=1.)


if __name__ == '__main__':
    main()
