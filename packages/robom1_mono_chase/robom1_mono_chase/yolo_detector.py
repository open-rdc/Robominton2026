"""YOLOv8/11 raw ONNX detector. Optional runtime; no PyTorch or ROS imports."""
import ast
import math
from pathlib import Path

import cv2
import numpy as np

from .core import Ball


def letterbox(image, size):
    height, width = image.shape[:2]
    scale = min(size[0]/width, size[1]/height)
    resized = (int(round(width*scale)), int(round(height*scale)))
    left, top = (size[0]-resized[0])//2, (size[1]-resized[1])//2
    canvas = np.full((size[1], size[0], 3), 114, np.uint8)
    canvas[top:top+resized[1], left:left+resized[0]] = cv2.resize(image, resized)
    tensor = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)/255.
    return tensor, scale, left, top


def decode(output, image_shape, scale, left, top, classes, confidence=.25, iou=.45):
    """Raw [1,4+classes,anchors] only. No objectness column or end-to-end NMS."""
    values = np.asarray(output)
    if values.ndim != 3 or values.shape[0] != 1 or values.shape[1] < 5 or values.shape[1] >= values.shape[2]:
        raise ValueError('Expected raw YOLOv8/11 [1,4+classes,anchors] ONNX output')
    rows = values[0].T
    candidates = []
    height, width = image_shape[:2]
    for class_id in classes:
        if class_id < 0 or class_id >= rows.shape[1]-4:
            raise ValueError('Requested class is absent from model output')
        selected = rows[np.isfinite(rows[:, 4+class_id]) & (rows[:, 4+class_id] >= confidence)]
        boxes, scores = [], []
        for row in selected:
            x, y, w, h = map(float, row[:4])
            if not all(math.isfinite(v) for v in (x,y,w,h)) or w <= 0 or h <= 0:
                continue
            x1, y1 = (x-w/2-left)/scale, (y-h/2-top)/scale
            w, h = w/scale, h/scale
            # Clipped silhouettes cannot support known-diameter range estimates.
            if x1 <= 0 or y1 <= 0 or x1+w >= width or y1+h >= height:
                continue
            if min(w, h) < 5 or not .5 <= w/h <= 2.:
                continue
            boxes.append([x1,y1,w,h]); scores.append(float(row[4+class_id]))
        kept = cv2.dnn.NMSBoxes(boxes, scores, confidence, iou) if boxes else []
        for index in np.asarray(kept, dtype=int).reshape(-1):
            x,y,w,h = boxes[index]
            candidates.append(dict(ball=Ball(x+w/2,y+h/2,(w+h)/2), bbox=[x,y,x+w,y+h],
                                   confidence=scores[index], class_id=class_id))
    return candidates


class YoloDetector:
    def __init__(self, filename, confidence=.25, classes=None, device='cpu', threads=2, image_size=640):
        if not Path(filename).is_file():
            raise ValueError('Model missing; run python3 scripts/download_ball_model.py first')
        if not math.isfinite(confidence) or not 0 < confidence < 1 or threads < 1:
            raise ValueError('Invalid YOLO confidence/thread count')
        try:
            import onnxruntime as ort
        except ImportError as error:
            raise RuntimeError('Install requirements-yolo.txt in the YOLO virtual environment') from error
        available = ort.get_available_providers()
        if device == 'cuda' and 'CUDAExecutionProvider' not in available:
            raise RuntimeError('CUDAExecutionProvider unavailable; use cpu or install the runtime matched to JetPack')
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        providers = ['CPUExecutionProvider'] if device == 'cpu' else ['CUDAExecutionProvider', 'CPUExecutionProvider']
        self.session = ort.InferenceSession(str(filename), sess_options=options, providers=providers)
        inputs = self.session.get_inputs()
        shape = inputs[0].shape
        if len(inputs) != 1 or len(shape) != 4 or shape[0] not in (1, 'batch') or shape[1] != 3:
            raise ValueError('Use a batch=1 NCHW float32 ONNX export')
        if image_size < 32 or image_size % 32:
            raise ValueError('YOLO image size must be a positive multiple of 32')
        if inputs[0].type != 'tensor(float)':
            raise ValueError('Use float32 ONNX input')
        self.input_name = inputs[0].name
        self.size = tuple(v if isinstance(v,int) else image_size for v in (shape[3],shape[2]))
        self.names = {}
        raw_names = self.session.get_modelmeta().custom_metadata_map.get('names', '{}')
        names = ast.literal_eval(raw_names)
        if isinstance(names, list):
            names = dict(enumerate(names))
        self.names = {int(k): str(v) for k,v in names.items()}
        if classes is None:
            allowed = {'sports ball','ball','tennis ball','tennis_ball','tennis-ball'}
            classes = [i for i,name in self.names.items() if name.lower() in allowed]
            if not classes:
                raise ValueError('No known ball class in model; explicitly set --yolo-classes')
        self.classes, self.confidence = classes, confidence
        self.metadata = dict(backend='yolo_onnx', model=Path(filename).name,
                             providers=self.session.get_providers(), input_size=list(self.size), diameter_method='yolo_bbox_mean')
        # Validate output convention before camera capture; warms the model too.
        self(np.zeros((self.size[1],self.size[0],3),np.uint8))

    def __call__(self, image, previous=None):
        tensor, scale, left, top = letterbox(image, self.size)
        predictions = self.session.run(None, {self.input_name: tensor})
        if len(predictions) != 1:
            raise ValueError('Use raw detect export with one output and nms=False')
        candidates = decode(predictions[0], image.shape, scale, left, top,
                            self.classes, self.confidence)
        if not candidates:
            return None, dict(self.metadata)
        # Re-detect the full image every frame; no predicted position on a miss.
        if previous is None:
            selected = max(candidates, key=lambda c:c['confidence'])
        else:
            selected = min(candidates, key=lambda c: math.hypot(c['ball'].u-previous.u,c['ball'].v-previous.v))
        meta = dict(self.metadata, confidence=selected['confidence'], bbox_xyxy=selected['bbox'],
                    class_id=selected['class_id'], class_name=self.names.get(selected['class_id'],str(selected['class_id'])))
        return selected['ball'], meta
