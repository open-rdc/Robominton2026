#!/usr/bin/env python3
"""Capture the real X11 RViz window including its live camera Image display.

Uses native screen capture only: no image synthesis, retouching or compositing.
Requires host Pillow, xwininfo and the existing sim container for --start-motion.
"""
import argparse
import ctypes
import ctypes.util
import json
from pathlib import Path
import re
import subprocess
import time
from PIL import ImageGrab


def rviz_window():
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    matches=[line for line in tree.splitlines() if 'chase_capture.rviz' in line and 'RViz' in line]
    if len(matches)!=1:
        raise RuntimeError('Expected one capture RViz window: '+str(matches))
    window=int(matches[0].strip().split()[0],16)
    info=subprocess.check_output(['xwininfo','-id',hex(window)],text=True)
    def number(label):
        return int(re.search(re.escape(label)+r':\s*(-?\d+)',info).group(1))
    x,y,w,h=[number(label) for label in ['Absolute upper-left X','Absolute upper-left Y','Width','Height']]
    return window,(x,y,x+w,y+h)


def foreground(window):
    lib=ctypes.CDLL(ctypes.util.find_library('X11'))
    display_type=ctypes.c_void_p; ulong=ctypes.c_ulong
    lib.XOpenDisplay.restype=display_type
    lib.XOpenDisplay.argtypes=[ctypes.c_char_p]
    display=lib.XOpenDisplay(None)
    if not display:raise RuntimeError('Cannot open X11 display')
    root,parent=ulong(),ulong();children=ctypes.POINTER(ulong)();count=ctypes.c_uint()
    lib.XQueryTree.argtypes=[display_type,ulong,ctypes.POINTER(ulong),ctypes.POINTER(ulong),ctypes.POINTER(ctypes.POINTER(ulong)),ctypes.POINTER(ctypes.c_uint)]
    lib.XRaiseWindow.argtypes=[display_type,ulong]
    lib.XSetInputFocus.argtypes=[display_type,ulong,ctypes.c_int,ulong]
    lib.XFlush.argtypes=[display_type]
    lib.XFree.argtypes=[ctypes.c_void_p]
    lib.XCloseDisplay.argtypes=[display_type]
    lib.XInternAtom.argtypes=[display_type,ctypes.c_char_p,ctypes.c_int]
    lib.XInternAtom.restype=ulong
    class Data(ctypes.Union):
        _fields_=[('b',ctypes.c_char*20),('s',ctypes.c_short*10),('l',ctypes.c_long*5)]
    class ClientMessage(ctypes.Structure):
        _fields_=[('type',ctypes.c_int),('serial',ulong),('send_event',ctypes.c_int),
                  ('display',display_type),('window',ulong),('message_type',ulong),('format',ctypes.c_int),('data',Data)]
    class Event(ctypes.Union):
        _fields_=[('client',ClientMessage),('pad',ctypes.c_long*24)]
    lib.XSendEvent.argtypes=[display_type,ulong,ctypes.c_int,ctypes.c_long,ctypes.POINTER(Event)]
    lib.XQueryTree(display,window,ctypes.byref(root),ctypes.byref(parent),ctypes.byref(children),ctypes.byref(count))
    event=Event();event.client.type=33;event.client.send_event=1;event.client.display=display
    event.client.window=window;event.client.format=32
    event.client.message_type=lib.XInternAtom(display,b'_NET_ACTIVE_WINDOW',0)
    event.client.data.l[0]=2;event.client.data.l[1]=0
    lib.XSendEvent(display,root.value,0,(1<<20)|(1<<19),ctypes.byref(event))
    lib.XFlush(display)
    if children:lib.XFree(children)
    lib.XCloseDisplay(display)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',default='benchmark_runs/rviz_capture')
    parser.add_argument('--output',default='docs/screenshots')
    parser.add_argument('--preview',action='store_true')
    parser.add_argument('--start-motion',action='store_true')
    args=parser.parse_args()
    folder,output=Path(args.input),Path(args.output);output.mkdir(parents=True,exist_ok=True)
    window,bbox=rviz_window()
    foreground(window);time.sleep(.4)
    if args.preview:
        filename=folder/'layout_foreground.png'
        ImageGrab.grab(bbox=bbox).save(filename)
        print(filename,bbox);return
    if args.start_motion:
        subprocess.run(['docker','exec','robominton-mono-capture','/usr/local/bin/robominton-entrypoint',
                        'ros2','service','call','/mono_chase/enable_motion','std_srvs/srv/SetBool','{data: true}'],check=True)
    foreground(window);time.sleep(.15)
    records=[]
    for name,threshold in [('approach_far',1.45),('approach_near',.95)]:
        end=time.monotonic()+20.
        while time.monotonic()<end:
            state=json.loads((folder/'state.json').read_text())
            fresh=0<=time.time()-state['timestamp_unix_s']<.5
            if fresh and state['horizontal_distance_m']<=threshold and state['speed_mps']>.1 and state['status'].get('valid'):
                started=time.time()
                filename=output/(name+'.png')
                ImageGrab.grab(bbox=bbox).save(filename)
                state.update(screenshot_filename=filename.name,capture_started_unix_s=started,
                             capture_finished_unix_s=time.time(),screen_bbox=list(bbox),
                             source='Native X11 capture of live RViz including its camera Image display; no compositing')
                (output/(name+'.json')).write_text(json.dumps(state,indent=2))
                records.append(dict(filename=str(filename),distance=state['horizontal_distance_m'],speed=state['speed_mps']))
                print(records[-1],flush=True);break
            time.sleep(.01)
        else:
            raise RuntimeError('No moving capture at '+str(threshold))
    print('Captured',json.dumps(records),flush=True)


if __name__=='__main__':
    main()
