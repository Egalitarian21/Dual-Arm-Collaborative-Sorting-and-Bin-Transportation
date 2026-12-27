"""Physical M2 bench trials. Use python -B trial.py --case stable --viewer."""
import argparse
import csv
import sys
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import mujoco as mj
from sensors import build, Reader, ws
from feedback import Monitor

sys.path.insert(0, str(ws.ROOT))
from vision import ParcelCamera

HERE = Path(__file__).resolve().parent
CASES = ('empty','one_sided','stable','dropped')
AXES = ('fx','fy','fz','tx','ty','tz')
FIELDS = ['attempt','time_s','arm','phase','state','gap_m','touch0','touch1','smooth0','smooth1']
FIELDS += [f'{prefix}_{axis}' for prefix in ('raw','world','comp','filtered') for axis in AXES]
FIELDS += ['ax','ay','az']


def fixture(case, size_index):
    """Two independent calibration stations. Only the fault rig knows the case."""
    def populate(w):
        size = ws.PARCEL_SIZES[size_index]
        for a,s in enumerate((-1,1)):
            x = s*.20
            if case == 'one_sided':
                # Rigid gauge land on just one side of the closing gap.
                ws.box(w,f'gauge{a}',(x,ws.IN_Y+s*.014,.021),(.018,.003,.020),ws.GOLD)
            elif case != 'empty':
                p = (x+s*.003,ws.IN_Y+s*.004,size[2]/2+.0001)
                body = ET.SubElement(w,'body',name=f'probe{a}',pos=ws.coords(p),
                                     euler=ws.coords([0,0,s*(size_index-1)*.18]))
                ET.SubElement(body,'freejoint')
                ws.box(body,f'part{a}',(0,0,0),size/2,ws.RGB[1-a],.04)
    return populate


def localize(camera,d):
    """Read only the RGB-D detections. No simulator associations."""
    _,found = camera.capture(d)
    result = []
    for s in (-1,1):
        near = [det for det in found if np.linalg.norm(det[1]-[s*.2,ws.IN_Y]) < .06]
        if len(near)>1:
            raise RuntimeError('Ambiguous calibration station')
        result.append(near[0] if near else None)
    return result


def run(case='stable', size=1, out=HERE.parents[1]/'results'/'M2_ForceFeedback', viewer=False):
    if case not in CASES or not 0 <= size <= 2:
        raise ValueError((case,size))
    m,d = build(mode='empty',fixture=fixture(case,size))
    readers = [Reader(m,d,arm) for arm in ws.ARMS]
    monitors = [Monitor(),Monitor()]
    camera = ParcelCamera(m)
    win = None
    rows = []
    # Ground truth is sampled separately, never fed to the controllers.
    heights = [[],[]]
    start = time.monotonic()
    attempt = 1
    history = []

    def tick(phase=None, fault=False):
        if fault:
            # Physical fault injection at the actuator only, not in sensor data.
            d.ctrl[[6,13]] = .037
        t = d.time
        ws.step(m,d)
        states = []
        if phase:
            for a,(reader,mon) in enumerate(zip(readers,monitors)):
                touch,raw,world,gap,accel,corrected = reader.read()
                state = mon.update(t,phase,touch,corrected,gap)
                states.append(state)
                rows.append((attempt,t,ws.ARMS[a],phase,state,gap,*touch,*mon.filtered_touch,
                             *raw,*world,*mon.compensated,*mon.filtered_wrench,*accel))
                if case in ('stable','dropped'):
                    heights[a].append(float(d.body(f'probe{a}').xpos[2]))
        if win and round(t/ws.DT)%5 == 0:
            if not win.is_running():
                raise KeyboardInterrupt
            win.sync()
            time.sleep(max(0,start+d.time-time.monotonic()))
        return states

    def move(targets,seconds):
        old = d.ctrl.copy()
        n = round(seconds/ws.DT)
        for k in range(1,n+1):
            u = k/n
            d.ctrl[:] = old + (targets-old)*(u*u*(3-2*u))
            tick()

    def targets(dz,grip):
        return np.array([v for a,(xy,yaw,w,h) in enumerate(goals)
                         for v in (*ws.ik(a,[*xy,h/2+.002+dz],yaw),
                                   w/2+.004 if grip else .037)])

    def dwell(phase,seconds):
        for _ in range(round(seconds/ws.DT)):
            states = tick(phase)
        return states

    try:
        if viewer:
            from mujoco import viewer as gui
            win = gui.launch_passive(m,d)
            win.cam.type = mj.mjtCamera.mjCAMERA_FIXED
            win.cam.fixedcamid = m.camera('close').id
        home = d.ctrl.copy()
        for _ in range(100):
            tick()
        detections = localize(camera,d)
        for attempt in (1,2):
            heights = [[],[]]
            # A blind close at a marked gauge station tests failure handling only.
            goals = [(det[1],det[3],det[4][1],det[4][2]) if det is not None
                     else ((s*.20,ws.IN_Y),0.,.032,.036)
                     for s,det in zip((-1,1),detections)]
            move(targets(.075,False),.55)
            move(targets(0,False),.45)
            dwell(None,.22)
            dwell('tare',.26)
            if not all(mon.calibrated for mon in monitors):
                raise RuntimeError('Invalid tare')
            d.ctrl[:] = targets(0,True)
            result = dwell('close',.38)
            lifted = result == ['contact','contact']
            if lifted:
                for k in range(1,301):
                    u = k/300
                    dz = .042*u*u*(3-2*u)
                    d.ctrl[:] = targets(dz,True)
                    result = tick('lift',case=='dropped' and attempt==1 and u>=.68)
                    if any(s in ('dropped','invalid','overload') for s in result):
                        # Hold the stopped command while both asynchronous filters settle.
                        # A second channel may cross its loss threshold one tick later.
                        for _ in range(60):
                            status = tick('hold')
                            for a,state in enumerate(status):
                                if result[a] not in ('dropped','invalid','overload'):
                                    result[a] = state
                        break
                else:
                    result = dwell('hold',.36)
                # Lower before opening. A lost grip stays open during recovery.
                before_lower = [round((h[-1]-h[0])*1000,2) if h else None for h in heights]
                for k in range(1,301):
                    u = k/300
                    d.ctrl[:] = targets(dz*(1-u*u*(3-2*u)),True)
                    for a,state in enumerate(result):
                        if state=='dropped':
                            d.ctrl[7*a+6] = .037
                    lower = tick('lower')
                    for a,state in enumerate(lower):
                        if state in ('dropped','invalid'):
                            result[a] = state
            d.ctrl[[6,13]] = .037
            released = dwell('release',.42)
            if released != ['released','released']:
                raise RuntimeError('Unload not confirmed. Retreat inhibited.')
            move(targets(.075,False),.45)
            move(home,.55)
            dwell(None,.15)
            after = localize(camera,d)
            verified = [bool(p is not None and q is not None and p[0]==q[0] and
                             np.linalg.norm(p[1]-q[1])<.012) for p,q in zip(detections,after)]
            history.append(dict(result=result,lifted=lifted,released=released,
                detected=[p is not None for p in detections],verified=verified,
                before_lower_mm=before_lower if lifted else None,
                peak_mm=[round((max(h)-h[0])*1000,2) if h else None for h in heights]))
            if result==['stable','stable'] or not all(verified):
                break
            detections = after
    finally:
        camera.renderer.close()
        if win:
            win.close()
    out = Path(out)
    out.mkdir(parents=True,exist_ok=True)
    with (out/f'{case}_{size}.csv').open('w',newline='',encoding='utf8') as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        writer.writerows([[round(float(v),7) if not isinstance(v,str) else v for v in row] for row in rows])
    return dict(case=case,size=size,attempts=history)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--case',choices=CASES,default='stable')
    parser.add_argument('--size',type=int,choices=range(3),default=1)
    parser.add_argument('--viewer',action='store_true')
    parser.add_argument('--out',type=Path,default=HERE/'demo')
    args = parser.parse_args()
    print(run(args.case,args.size,args.out,args.viewer))
