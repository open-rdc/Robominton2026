#!/usr/bin/env python3
"""Export benchmark metrics and figures from measured per-frame results."""
import argparse
import csv
import importlib.metadata
import json
from pathlib import Path
import sys

import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'packages'/'robom1_mono_chase'))
from robom1_mono_chase.recognition_benchmark import centre_hit,summarize


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',default='benchmark_runs/recognition_comparison')
    parser.add_argument('--output',default='reports/recognition_comparison')
    args=parser.parse_args()
    source,destination=Path(args.input),Path(args.output)
    destination.mkdir(parents=True,exist_ok=True)
    summary=json.loads((source/'summary.json').read_text())
    rows=json.loads((source/'rows.json').read_text())
    manifest=json.loads((source/'dataset.json').read_text())
    truth={item['id']:item for item in manifest}
    for row in rows:
        row['centre_hit']=centre_hit(row['predicted_box'],truth[row['id']]['truth']['bbox_xyxy'])
    for backend,result in summary['results'].items():
        selected=[row for row in rows if row['backend']==backend]
        result['overall']=summarize(selected)
        result['groups']={group:summarize([row for row in selected if row['group']==group])
                          for group in sorted({row['group'] for row in selected})}
    summary['protocol'].update(centre_hit_definition='predicted centre inside ground-truth circle radius',
                              opencv_threshold=180,yolo_confidence=.25,yolo_input_size=[640,640],
                              florence_model='microsoft/Florence-2-base-ft',
                              florence_revision='f6c1a25888ffc1d945ee8a1a77ac833c7303d46e',
                              florence_max_new_tokens=256,florence_num_beams=1)
    summary['environment']['versions']={name:importlib.metadata.version(name)
        for name in ['torch','torchvision','onnxruntime','transformers','timm','Pillow']}
    cpuinfo=Path('/proc/cpuinfo')
    if cpuinfo.exists():
        summary['environment']['cpu']=next(line.split(':',1)[1].strip()
            for line in cpuinfo.read_text().splitlines() if line.startswith('model name'))
    for name,value in [('summary.json',summary),('rows.json',rows),('dataset.json',manifest)]:
        (destination/name).write_text(json.dumps(value,indent=2))
    with (destination/'metrics.csv').open('w') as stream:
        fields=['backend','group']+list(next(iter(summary['results'].values()))['overall'])
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for backend,result in summary['results'].items():
            writer.writerow(dict(backend=backend,group='all',**result['overall']))
            for group,value in result['groups'].items():
                writer.writerow(dict(backend=backend,group=group,**value))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    names=list(summary['results'])
    labels=[{'opencv':'OpenCV','yolo':'YOLOv8 tennis','florence2':'Florence-2'}[name] for name in names]
    metrics=[summary['results'][name]['overall'] for name in names]
    fig,axes=plt.subplots(1,4,figsize=(15,4),layout='constrained')
    for axis,key,title in zip(axes[:3],['centre_hit_recall','recall','negative_false_positive_rate'],
                             ['Centre hit / 48 positives','Box IoU >= 0.5 / 48 positives','False detection / 12 negatives']):
        values=[m[key]*100 for m in metrics]
        axis.bar(labels,values,color=['#3478bb','#e79b32','#55985a'])
        axis.set_ylim(0,112);axis.set_ylabel('%');axis.set_title(title,fontsize=11)
        axis.tick_params(axis='x',rotation=20)
        for index,value in enumerate(values):
            axis.text(index,value+2,'{:.1f}%'.format(value),ha='center',fontsize=9)
    values=[m['processing_median_ms'] for m in metrics]
    axes[3].bar(labels,values,color=['#3478bb','#e79b32','#55985a'])
    axes[3].set_yscale('log');axes[3].set_ylabel('ms, logarithmic scale')
    axes[3].set_title('CPU median per image',fontsize=11);axes[3].tick_params(axis='x',rotation=20)
    for index,value in enumerate(values):
        axes[3].text(index,value*1.25,'{:.2f}'.format(value),ha='center',fontsize=9)
    axes[3].set_ylim(.1,max(values)*3)
    fig.suptitle('Shared synthetic camera: 640 x 480, 50 mm ball. Offline CPU evaluation; not Jetson results.',fontsize=12)
    fig.savefig(destination/'comparison.png',dpi=160)
    plt.close(fig)
    cases=['ideal_006','ideal_012','dim_020','distractor_032','throw_042','no_ball_048']
    panels=[]
    for sample_id in cases:
        original=cv2.imread(str(source/'frames'/(sample_id+'.png')))
        images=[]
        for backend in ['truth']+names:
            image=original.copy()
            box=truth[sample_id]['truth']['bbox_xyxy'] if backend=='truth' else next(row for row in rows if row['id']==sample_id and row['backend']==backend)['predicted_box']
            if box:
                x1,y1,x2,y2=map(round,box)
                cv2.rectangle(image,(x1,y1),(x2,y2),(0,255,0) if backend=='truth' else (0,100,255),2)
            cv2.putText(image,backend+' / '+sample_id,(8,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),1)
            if not box:
                cv2.putText(image,'NO BOX',(8,52),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,200,255),1)
            images.append(cv2.resize(image,(320,240)))
        panels.append(np.hstack(images))
    cv2.imwrite(str(destination/'examples.jpg'),np.vstack(panels))
    print(json.dumps({name:value['overall'] for name,value in summary['results'].items()},indent=2))
    print('Saved report:',destination)


if __name__=='__main__':
    main()
