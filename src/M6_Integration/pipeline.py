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
    previous = None
    for _ in range(3):
        c.idle(.06)
        belt,slots = c.cam.read(c.d,y,x)
        pose = c.cam.bin_pose()
        # Initial location is a workspace gate, not a commanded grasp point.
        limit = .020 if c.phase=='inspect' else .006
        if (pose is None or np.linalg.norm(pose.center-[x,y])>limit
                or abs(pose.yaw)>np.deg2rad(5)
                or previous is not None and np.max(abs(pose.grips-previous.grips))>.002):
            c.log('handle mismatch',xy=None if pose is None else pose.center.tolist())
            return False
        previous = pose
        if (belt or len(slots)!=7 or len(c.success)!=7 or c.pending or c.book.ids or c.book.slots
                or any(r.read()[3]<.05 for r in c.readers)
                or sorted(p.color for p in slots.values())!=sorted(c.expected.values())
                or any(not fits(p,a,pose.center,pose.yaw) for (a,i),p in slots.items())):
            c.log('inspection failed',slots=list(slots),belt=len(belt))
            return False
    return True


def dispatch(c):
    c.phase = 'inspect'
    if not inspection(c,0.,0.):
        return False
    c.phase = 'carry'
    def observe(m,d):
        c.guard.contacts(d,'carry')  # Post-run scoring only.
        if c.hook:
            c.hook(m,d,c.phase)
    c.transfer = carry(c.m,c.d,on_step=observe,camera=c.cam,guard=c.guard)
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


def randomized_cell(seed):
    """Change the initial, empty bin only. No offset is passed to the policy."""
    def shift(world):
        rng = np.random.default_rng([seed,5058])
        x,y = rng.uniform(-.010,.010,2)
        yaw = rng.uniform(-np.pi/60,np.pi/60)
        box = world.find("body[@name='bin']")
        box.set('pos',ws.coords([x,y,.0001]))
        box.set('euler',ws.coords([0.,0.,yaw]))
    return build(seed,fixture=shift)


def run(seed,mode='dynamic',fault='',hook=None,out=None,policy='predict',sort_only=False,
        vary_bin=False):
    model = randomized_cell(seed) if vary_bin else None
    c = (MovingCell if mode=='dynamic' else Cell)(seed,hook,policy,fault,model=model)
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
    report = dict(seed=seed,mode=mode,policy=policy,fault=fault,vary_bin=vary_bin,
                  ok=bool(ok and final==7 and not c.guard.episodes and not c.guard.unexpected),
                  error=error,sorted=sorted_count,final=final,seconds=round(c.d.time,4),
                  sort_s=round(sort_time or c.d.time,4),parallel_s=round(c.parallel,4),
                  wait_s=round(c.wait,4),stops=c.stops,downtime_s=round(c.downtime,4),
                  misses=c.misses,lost=c.lost,retries=c.retries,attempts=c.jobs,grasps=c.grasps,
                  collisions=c.guard.episodes,gap_mm=round(c.guard.minimum*1000,3),
                  depth_frames=c.guard.scene.frames,depth_checks=c.guard.scene.tests,
                  unexpected=sorted(c.guard.unexpected),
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
    parser.add_argument('--out',type=Path,default=HERE.parents[1]/'results'/'M6_Integration')
    parser.add_argument('--viewer',action='store_true')
    parser.add_argument('--vary-bin',action='store_true',
                        help='randomize initial bin XY by ±10 mm and yaw by ±3 degrees')
    args = parser.parse_args()
    view = Viewer() if args.viewer else None
    try:
        report = run(args.seed,args.mode,args.fault,out=args.out,hook=view,vary_bin=args.vary_bin)
    finally:
        if view:
            view.close()
    print({k:v for k,v in report.items() if k not in ('carry','events')})
    if not report['ok']:
        print(report['events'][-3:],report['carry'])
        sys.exit(1)
