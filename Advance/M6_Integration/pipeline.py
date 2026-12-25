"""One uninterrupted physics state from infeed through dispatch."""
import argparse
import csv
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/f) for f in ('M5_DynamicInfeed','M3_CooperativeTransportation')]
from tracking import MovingCell
from sorting import Cell
from camera import fits,ws,np,mj,build
from carry import carry


def inspection(c,x,y):
    """Three consecutive camera frames. Ignore all simulator object identities."""
    for _ in range(3):
        c.idle(.06)
        belt,slots = c.cam.read(c.d,y,x)
        handle_center = c.cam.handles()
        if handle_center is None or np.linalg.norm(handle_center-[x,y])>.006:
            c.log('handle mismatch',xy=None if handle_center is None else handle_center.tolist())
            return False
        if (belt or len(slots)!=7 or len(c.success)!=7 or c.pending or c.book.ids or c.book.slots
                or any(r.read()[3]<.05 for r in c.readers)
                or sorted(p.color for p in slots.values())!=sorted(c.expected.values())
                or any(not fits(p,a,handle_center) for (a,i),p in slots.items())):
            c.log('inspection failed',slots=list(slots),belt=len(belt))
            return False
    return True


def dispatch(c):
    c.phase = 'inspect'
    if not inspection(c,0.,0.):
        return False
    c.phase = 'carry'
    def observe(m,d):
        c.guard.observe(d,'carry')
        if c.hook:
            c.hook(m,d,c.phase)
    c.transfer = carry(c.m,c.d,on_step=observe)
    if not c.transfer['ok']:
        c.log('transport rejected',reason=c.transfer['reason'])
        return False
    c.phase = 'landed'
    if not inspection(c,0.,ws.OUT_Y):
        return False
    c.phase = 'dispatch'
    for k in range(2750):
        # Trapezoidal velocity profile: 0.50 m travel, 0.10 m/s cruise.
        c.tick(out=.10*min(1.,(k+.5)/250,(2749.5-k)/250))
    c.phase = 'exit'
    # Exit line X=0.30 m. Trailing handle clears it by ~14 mm.
    return inspection(c,.50,ws.OUT_Y)


def score(c):
    """Independent post-run geometry audit. Never used to command the arms."""
    b = c.d.body('bin')
    rot = b.xmat.reshape(3,3)
    correct = 0
    for i in range(7):
        geom = c.m.geom(f'color{i}')
        p = c.d.body(f'cube{i}')
        center = rot.T@(p.xpos-b.xpos)
        radius = abs(rot.T@p.xmat.reshape(3,3))@geom.size
        sign = 1 if geom.rgba[0]>geom.rgba[2] else -1
        correct += int(.0025+radius[0]-.0005 <= sign*center[0] <= .140-radius[0]+.0005
                       and abs(center[1])+radius[1]<=.0855
                       and .004 <= center[2]-radius[2] and center[2]+radius[2]<.061)
    return correct


def run(seed,mode='dynamic',fault='',hook=None,out=None,policy='predict',sort_only=False):
    c = (MovingCell if mode=='dynamic' else Cell)(seed,hook,policy,fault)
    c.transfer = None
    ok = False
    error = None
    sorted_count = 0
    sort_time = None
    try:
        ready = c.sort()
        sort_time = c.d.time
        sorted_count = score(c)
        if not ready:
            error = 'sorting inspection'
        else:
            ok = sort_only or dispatch(c)
            if not ok:
                error = c.phase
    except (RuntimeError,ValueError) as exc:
        error = str(exc)
    finally:
        c.cam.close()
    final = score(c)
    report = dict(seed=seed,mode=mode,policy=policy,fault=fault,
                  ok=bool(ok and final==7 and not c.guard.episodes and not c.guard.unexpected),
                  error=error,sorted=sorted_count,final=final,seconds=round(c.d.time,4),
                  sort_s=round(sort_time or c.d.time,4),parallel_s=round(c.parallel,4),
                  wait_s=round(c.wait,4),stops=c.stops,downtime_s=round(c.downtime,4),
                  misses=c.misses,lost=c.lost,retries=c.retries,attempts=c.jobs,grasps=c.grasps,
                  collisions=c.guard.episodes,gap_mm=round(c.guard.minimum*1000,3),
                  pair=c.guard.pair,checks=c.guard.checks,carry=c.transfer,events=c.events)
    if out:
        out = Path(out)
        out.mkdir(parents=True,exist_ok=True)
        (out/'batch.json').write_text(json.dumps(report,indent=2),encoding='utf8')
        with (out/'forces.csv').open('w',newline='') as f:
            w = csv.writer(f)
            w.writerow(['time_s','arm','phase','state','finger0_N','finger1_N','world_z_N','corrected_z_N'])
            w.writerows(c.trace)
    return report


class Viewer:
    """Optional real-time display. Closing the window stops the replay."""
    def __init__(self):
        self.window = None

    def __call__(self,m,d,phase):
        import time
        if self.window is None:
            from mujoco import viewer
            self.window = viewer.launch_passive(m,d)
            self.window.cam.type = mj.mjtCamera.mjCAMERA_FIXED
            self.window.cam.fixedcamid = m.camera('main').id
            self.start = time.monotonic()
        if round(d.time/ws.DT)%8==0:
            if not self.window.is_running():
                raise KeyboardInterrupt
            self.window.sync()
            time.sleep(max(0,self.start+d.time-time.monotonic()))

    def close(self):
        if self.window is not None:
            self.window.close()


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed',type=int,default=7)
    parser.add_argument('--mode',choices=['dynamic','indexed'],default='dynamic')
    parser.add_argument('--fault',choices=['miss','lost',''],default='')
    parser.add_argument('--out',type=Path,default=HERE/'results')
    parser.add_argument('--viewer',action='store_true')
    args = parser.parse_args()
    view = Viewer() if args.viewer else None
    try:
        report = run(args.seed,args.mode,args.fault,out=args.out,hook=view)
    finally:
        if view:
            view.close()
    print({k:v for k,v in report.items() if k not in ('carry','events')})
    if not report['ok']:
        print(report['events'][-3:],report['carry'])
        sys.exit(1)
