#!/usr/bin/env python3
"""Compare OpenCV, existing tennis-ball YOLO and Florence-2 on the same sim frames."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import platform
import sys
import time

import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'packages'/'robom1_mono_chase'))
from robom1_mono_chase.core import detect_ball,locate_ball
from robom1_mono_chase.recognition_benchmark import dataset,intersection_over_union,summarize,centre_hit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backends',default='opencv,yolo,florence2')
    parser.add_argument('--yolo-model',default='models/tennis_ball.onnx')
    parser.add_argument('--florence-model',default='models/florence2_base_ft')
    parser.add_argument('--florence-task',choices=['grounding','od'],default='grounding')
    parser.add_argument('--output',default='benchmark_runs/recognition_comparison')
    args = parser.parse_args()
    backends = args.backends.split(',')
    if set(backends)-{'opencv','yolo','florence2'}:
        parser.error('Unknown backend')
    output = Path(args.output); output.mkdir(parents=True,exist_ok=True)
    cv2.setNumThreads(1)
    samples = dataset()
    manifest = []
    for sample in samples:
        folder = output/'frames'; folder.mkdir(exist_ok=True)
        cv2.imwrite(str(folder/(sample['id']+'.png')),sample['image'])
        manifest.append(dict(id=sample['id'],group=sample['group'],positive=sample['positive'],
                             truth=sample['truth'],focal=sample['focal'],
                             image_sha256=hashlib.sha256(sample['image'].tobytes()).hexdigest()))
    (output/'dataset.json').write_text(json.dumps(manifest,indent=2))
    summary = dict(protocol=dict(input_size=[640,480],matching_iou=.5,selected_candidates_per_frame=1,
                   dataset='shared ROS fixture renderer; 48 positives and 12 negatives',
                   florence_task=args.florence_task,florence_query='a ball',
                   runtime='CPU only; YOLO and Florence 2 threads; OpenCV 1 thread; float32',
                   cold_start_excluded=True,offline=True,
                   opencv_threshold=180,yolo_confidence=.25,yolo_input_size=[640,640],
                   florence_model='microsoft/Florence-2-base-ft',
                   florence_revision='f6c1a25888ffc1d945ee8a1a77ac833c7303d46e',
                   florence_max_new_tokens=256,florence_num_beams=1),
                   environment=dict(python=sys.version,platform=platform.platform(),opencv=cv2.__version__,numpy=np.__version__),
                   results={})
    rows = []
    for backend in backends:
        started = time.perf_counter()
        if backend == 'opencv':
            def detector(image):
                return detect_ball(image),dict(backend='opencv_threshold')
        elif backend == 'yolo':
            from robom1_mono_chase.yolo_detector import YoloDetector
            detector = YoloDetector(args.yolo_model)
        else:
            from robom1_mono_chase.florence_detector import FlorenceDetector
            detector = FlorenceDetector(args.florence_model,task=args.florence_task)
        startup_s = time.perf_counter()-started
        started = time.perf_counter(); detector(samples[0]['image']); warmup_ms=(time.perf_counter()-started)*1000
        print(backend,'loaded_s',round(startup_s,3),'warmup_ms',round(warmup_ms,2),flush=True)
        backend_rows = []
        for index,sample in enumerate(samples):
            started = time.perf_counter(); ball,metadata = detector(sample['image']); elapsed = (time.perf_counter()-started)*1000
            predicted_box = None
            if ball:
                predicted_box = metadata.get('bbox_xyxy') or [ball.u-ball.diameter/2,ball.v-ball.diameter/2,
                                                            ball.u+ball.diameter/2,ball.v+ball.diameter/2]
            truth_box = sample['truth']['bbox_xyxy']
            iou = intersection_over_union(predicted_box,truth_box)
            matched = bool(sample['positive'] and ball and iou>=.5)
            position_error = centre_error = None
            if matched:
                focal = sample['focal']
                k = np.array([[focal,0,320],[0,focal,240],[0,0,1.]])
                position = locate_ball(ball,k,np.zeros(5),'plumb_bob')
                position_error = float(np.linalg.norm(position-sample['truth']['optical_xyz_m']))
                centre_error = float(np.hypot(ball.u-(truth_box[0]+truth_box[2])/2,
                                              ball.v-(truth_box[1]+truth_box[3])/2))
            row = dict(backend=backend,id=sample['id'],group=sample['group'],positive=sample['positive'],
                       predicted=bool(ball),matched=matched,centre_hit=centre_hit(predicted_box,truth_box),iou=iou,processing_ms=elapsed,
                       centre_error_px=centre_error,position_error_m=position_error,
                       predicted_box=predicted_box,metadata=metadata)
            if backend == 'florence2':
                row['raw_generation'] = detector.last_raw
            backend_rows.append(row); rows.append(row)
            if (index+1)%10 == 0:
                print(backend,index+1,'/',len(samples),flush=True)
            (output/'rows.json').write_text(json.dumps(rows,indent=2))
        groups = {group:summarize([row for row in backend_rows if row['group']==group])
                  for group in sorted({s['group'] for s in samples})}
        summary['results'][backend]=dict(overall=summarize(backend_rows),groups=groups,
                                         startup_s=startup_s,warmup_ms=warmup_ms)
        (output/'summary.json').write_text(json.dumps(summary,indent=2))
        print(backend,json.dumps(summary['results'][backend]['overall']),flush=True)
        del detector
        import gc
        gc.collect()
    with (output/'metrics.csv').open('w') as stream:
        keys=['backend','group','frames','positives','negatives','tp','fp','fn','recall','centre_hit_recall','precision',
              'negative_false_positive_rate','position_rmse_m','centre_error_mean_px','processing_median_ms',
              'processing_p95_ms','throughput_fps','within_30hz_fraction']
        writer=csv.DictWriter(stream,fieldnames=keys); writer.writeheader()
        for backend,value in summary['results'].items():
            writer.writerow(dict(backend=backend,group='all',**value['overall']))
            for group,metrics in value['groups'].items():
                writer.writerow(dict(backend=backend,group=group,**metrics))
    print('Saved',output,flush=True)


if __name__ == '__main__':
    main()
