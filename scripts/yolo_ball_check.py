#!/usr/bin/env python3
"""Run YOLO on a saved image; no USB camera/ROS needed."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'packages'/'robom1_mono_chase'))
from robom1_mono_chase.yolo_detector import YoloDetector


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image')
    parser.add_argument('--model',default='models/tennis_ball.onnx')
    parser.add_argument('--confidence',type=float,default=.25)
    parser.add_argument('--imgsz',type=int,default=640)
    parser.add_argument('--output',help='Optional JSON report filename')
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None:
        parser.error('Cannot read image')
    model = YoloDetector(args.model,confidence=args.confidence,image_size=args.imgsz)
    started = time.perf_counter()
    ball, metadata = model(image)
    result = dict(detected=ball is not None,processing_ms=(time.perf_counter()-started)*1000,
                  detection=(vars(ball) if ball else None),detector=metadata)
    text = json.dumps(result,indent=2)
    print(text)
    if args.output:
        Path(args.output).write_text(text+'\n')


if __name__ == '__main__':
    main()
