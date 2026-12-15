"""Deterministic sim-image benchmark; ground truth is used only in evaluation."""
import math

import cv2
import numpy as np

from .ballistics import thrown_ball
from .synthetic_camera import render_ball_image


def dataset():
    samples = []
    base = np.array([1.,0.,0.])
    def add(group,target,focal=500.,pitch=0.,transform=None,visible=True):
        image,truth = render_ball_image(target,base,0.,pitch,focal,visible=visible)
        if visible:
            assert truth['fully_visible'], (group,truth)
        else:
            truth['bbox_xyxy'] = None
        if transform:
            image = transform(image)
        samples.append(dict(id='{}_{:03d}'.format(group,len(samples)),group=group,image=image,
                            truth=truth,focal=focal,positive=visible))
    for depth in [.7,1.,2.,3.,4.,5.]:
        for offset in [-.15,0.,.15]:
            add('ideal',base+np.array([.12+depth,offset*depth,1.]))
    for group in ('dim','blur','distractor'):
        for depth in [1.,1.5,2.,3.,4.,5.]:
            def transform(image):
                if group == 'dim':
                    return (image.astype(float)*.55).astype(np.uint8)
                if group == 'blur':
                    kernel = np.zeros((9,9),np.float32); kernel[4,:] = 1/9
                    return cv2.filter2D(image,-1,kernel)
                image = image.copy()
                cv2.rectangle(image,(500,300),(550,350),(245,245,245),-1)
                return image
            add(group,base+np.array([.12+depth,.05*depth,1.]),transform=transform)
    origin,velocity = base+np.array([2.,.6,1.]),np.array([-.6,-.05,1.5])
    _,_,duration = thrown_ball(origin,velocity,0.)
    for elapsed in np.linspace(0.,duration,12):
        target,_,_ = thrown_ball(origin,velocity,float(elapsed))
        add('throw',target,focal=250.,pitch=.6)
    for index in range(12):
        def transform(image):
            if index%3 == 1:
                cv2.rectangle(image,(240,180),(280,220),(245,245,245),-1)
            elif index%3 == 2:
                image = image+np.random.default_rng(100+index).integers(0,15,image.shape,dtype=np.uint8)
            return image
        add('no_ball',base+np.array([2.,0.,1.]),transform=transform,visible=False)
    return samples


def intersection_over_union(a,b):
    if a is None or b is None:
        return 0.
    area = max(0.,min(a[2],b[2])-max(a[0],b[0]))*max(0.,min(a[3],b[3])-max(a[1],b[1]))
    total = max(0.,a[2]-a[0])*max(0.,a[3]-a[1])+max(0.,b[2]-b[0])*max(0.,b[3]-b[1])-area
    return area/total if total>0 else 0.


def centre_hit(predicted,truth):
    if predicted is None or truth is None:
        return False
    distance = math.hypot((predicted[0]+predicted[2])/2-(truth[0]+truth[2]-1)/2,
                          (predicted[1]+predicted[3])/2-(truth[1]+truth[3]-1)/2)
    return distance <= min(truth[2]-truth[0],truth[3]-truth[1])/2


def summarize(rows):
    positives = sum(row['positive'] for row in rows)
    negatives = len(rows)-positives
    tp = sum(row['matched'] for row in rows)
    fp = sum(row['predicted'] and not row['matched'] for row in rows)
    fp_negative = sum(row['predicted'] and not row['positive'] for row in rows)
    elapsed = np.array([row['processing_ms'] for row in rows])
    errors = [row['position_error_m'] for row in rows if row['position_error_m'] is not None]
    centres = [row['centre_error_px'] for row in rows if row['centre_error_px'] is not None]
    return dict(frames=len(rows),positives=positives,negatives=negatives,tp=tp,fp=fp,fn=positives-tp,
                recall=(tp/positives if positives else None),
                centre_hit_recall=(sum(row.get('centre_hit',row['matched']) for row in rows)/positives if positives else None),precision=(tp/(tp+fp) if tp+fp else None),
                negative_false_positive_rate=(fp_negative/negatives if negatives else None),
                position_rmse_m=(float(np.sqrt(np.mean(np.square(errors)))) if errors else None),
                centre_error_mean_px=(float(np.mean(centres)) if centres else None),
                processing_median_ms=float(np.median(elapsed)),processing_p95_ms=float(np.percentile(elapsed,95)),
                throughput_fps=float(1000/np.mean(elapsed)),
                within_30hz_fraction=float(np.mean(elapsed<=1000/30)))
