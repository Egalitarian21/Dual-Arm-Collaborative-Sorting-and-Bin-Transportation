"""Indexed sorting, shared reservations and force-gated manipulation."""
from dataclasses import dataclass
from camera import Camera, ws, build, Reader, Monitor, mj, np, fits
from safety import Guard, Reservations
from depth_guard import DepthGuard
from feedback import Config

DT = ws.DT
OPEN = .037
T = [('approach',.65),('descend',.46),('tare',.26),('close',.32),
     ('lift',.64),('hold',.18),('transport',.92),('lower',.58),
     ('release',.39),('withdraw',.48),('return',.68)]
TOTAL = sum(round(t/DT) for _,t in T)
CONTACT = 1.37


@dataclass
class Job:
    arm: int
    part: object
    slot: int
    delay: int = 0
    miss: bool = False

    def path(self,now,pose):
        a,p = self.arm,self.part
        def q(xyz,yaw=0):
            return np.array(ws.ik(a,xyz,yaw))
        home = q(ws.HOME[a])
        target = pose.to_world(ws.SLOTS[1-p.color,self.slot])
        height = p.height()+.002
        pick = lambda t,z:q([*p.predict(now+self.delay*DT+t),z],p.yaw)
        high = .132
        phases,poses = [],[]
        t = 0.
        place = q([*target,high],pose.yaw)
        low = q([*target,height+ws.FLOOR+.001],pose.yaw)
        for phase,duration in T:
            n = round(duration/DT)
            def command(u):
                b = u*u*(3-2*u)
                time = t+u*duration
                if phase=='approach':
                    joint = home+b*(pick(time,.102)-home)
                    if p.xy[0]*(2*a-1)<0:
                        xyz = (1-b)*ws.HOME[a]+b*np.r_[p.predict(now+time),.102]
                        xyz[2] += .025*np.sin(np.pi*b)
                        joint = q(xyz,b*p.yaw)
                elif phase=='descend':
                    joint = pick(time,.102+b*(height-.102))
                elif phase in ('tare','close'):
                    joint = pick(time,height)
                elif phase=='lift':
                    joint = pick(time,height+b*(high-height))
                elif phase=='hold':
                    joint = pick(time,high)
                elif phase=='transport':
                    joint = pick(t,high)*(1-b)+place*b
                elif phase=='lower':
                    joint = place*(1-b)+low*b
                elif phase=='release':
                    joint = low
                elif phase=='withdraw':
                    joint = low*(1-b)+place*b
                else:
                    joint = place*(1-b)+home*b
                grip = p.size[1]/2+.004 if phase in ('close','lift','hold','transport','lower') else OPEN
                return [*joint,grip]
            points = np.unique(np.r_[np.arange(0,n,10),n])
            values = np.array([command(i/n) for i in points])
            poses.append(np.column_stack([np.interp(np.arange(1,n+1),points,col) for col in values.T]))
            phases.extend([phase]*n)
            t += duration
        return np.vstack(poses),phases


class Cell:
    def __init__(self,seed,hook=None,policy='predict',fault='',model=None):
        self.seed = seed
        self.m,self.d = model or build(seed)
        self.cam = Camera(self.m)
        self.guard = Guard(self.m)
        self.guard.scene = DepthGuard(self.guard.robot)
        self.readers = [Reader(self.m,self.d,arm) for arm in ws.ARMS]
        self.book = Reservations()
        self.home = self.d.ctrl.copy()
        self.hook = hook
        self.policy,self.fault = policy,fault
        self.events,self.trace,self.jobs = [],[],[]
        self.count = [0,0]
        self.stops = self.misses = self.lost = self.retries = 0
        self.parallel = self.downtime = self.wait = self.travel = 0.
        self.speed = 0.
        self.phase = 'scan'
        self.expected = {}
        self.pending = {}
        self.success = set()
        self.grasps = []

    def log(self,event,**details):
        self.events.append(dict(time=round(self.d.time,4),event=event,**details))

    def tick(self,speed=0.,out=0.):
        if self.d.time>100:
            raise RuntimeError('batch timeout')
        if speed==0 and self.speed>0:
            self.stops += 1
            self.log('stop',reason=self.phase)
        elif speed>0 and self.speed==0:
            self.log('start',speed=speed)
        self.speed = speed
        self.travel += speed*DT
        if speed==0:
            self.downtime += DT
        ws.step(self.m,self.d,speed,out)
        self.guard.observe(self.d)
        self.guard.contacts(self.d)  # Audit only, never queried by the scheduler.
        if self.hook:
            self.hook(self.m,self.d,self.phase)

    def idle(self,duration,speed=0.):
        for _ in range(round(duration/DT)):
            self.tick(speed)

    def scan(self,initial=False):
        parts,slots = self.cam.read(self.d)
        if initial:
            if len(parts)!=7:
                raise RuntimeError(f'initial count {len(parts)}')
            for uid,p in enumerate(parts):
                p.uid = uid
                self.expected[uid] = p.color
                self.pending[uid] = p
        else:
            if len(parts)!=len(self.pending):
                raise RuntimeError('infeed count mismatch')
            for (uid,old),p in zip(sorted(self.pending.items()),parts):
                if p.color!=old.color or not np.array_equal(p.size,old.size):
                    raise RuntimeError(f'lost track {uid}')
                p.uid = uid
                self.pending[uid] = p
        return parts,slots

    def reserve(self,jobs):
        for j in jobs:
            if not self.book.claim(j.part.uid,(1-j.part.color,j.slot)):
                self.log('contention',uid=j.part.uid)
                raise RuntimeError('target already reserved')

    def plan(self,jobs):
        self.cam.frame(self.d)
        pose = self.cam.bin_pose()
        if pose is None:
            raise RuntimeError('blocked path: bin not localized')
        self.guard.observe(self.d)
        self.guard.scene.update(self.cam,self.guard.current,jobs)
        self.log('bin measurement',center=pose.center.tolist(),yaw=float(pose.yaw))
        delays = [0,400,1050,1350,1675,1900]
        if TOTAL>3000:  # Longer common-reach profiles need a wider offset search.
            delays.extend([2050,2350,2650,2950,3250])
        for delay in (*delays,TOTAL):
            if self.policy=='exclusive' and len(jobs)>1 and delay<TOTAL:
                continue
            if len(jobs)==1 and delay:
                break
            jobs[-1].delay = delay
            path = np.tile(self.home,(TOTAL+delay,1))
            phases = [['idle']*len(path) for _ in range(2)]
            for j in jobs:
                q,states = j.path(self.d.time,pose)
                start = j.delay
                path[start:start+TOTAL,j.arm*7:j.arm*7+7] = q
                phases[j.arm][start:start+TOTAL] = states
            lo,hi = self.m.actuator_ctrlrange.T
            if np.any(path<lo-1e-6) or np.any(path>hi+1e-6):
                raise RuntimeError('joint limit')
            margin = self.guard.predict(self.d,path)
            self.log('prediction',gap=margin,delay=delay*DT,depth_hit=self.guard.scene.last_hit)
            if margin>=.06:
                self.wait += delay*DT
                return path,phases
        raise RuntimeError('blocked path')

    def execute(self,jobs,speed=0.):
        self.reserve(jobs)
        try:
            path,phases = self.plan(jobs)
        except (ValueError,RuntimeError):
            for j in jobs:
                self.book.release(j.part.uid,(1-j.part.color,j.slot))
            self.phase = 'blocked'
            self.idle(.12)
            self.log('blocked',action='stop and rescan')
            self.scan()
            if len(jobs)<2 or self.retries:
                raise
            self.retries += 1
            first = jobs[0]
            return self.execute([Job(first.arm,self.pending[first.part.uid],first.slot)])
        # Yaw slews change the tool gravity moment in world coordinates.
        monitors = [Monitor(Config(torque_limit=.45)) for _ in range(2)]
        states = ['pending']*2
        failed = set()
        self.jobs.extend(j.part.uid for j in jobs)
        self.log('assigned',targets=[(j.arm,j.part.uid,j.slot) for j in jobs])
        travel_at_scan = self.travel
        records = {j.arm:dict(uid=j.part.uid,arm=j.arm,lifted=False,dropped=False) for j in jobs}
        self.grasps.extend(records.values())
        for k,command in enumerate(path):
            scene = self.guard.scene
            if self.d.time-scene.time >= scene.PERIOD-1e-8:
                self.cam.frame(self.d)
                scene.update(self.cam,self.guard.current,jobs,[seq[k] for seq in phases])
                scene.lookahead(path,k)
            self.d.ctrl[:] = command
            self.phase = '+'.join(phases[j.arm][k] for j in jobs)
            if len(jobs)==2 and all(phases[a][k]!='idle' for a in range(2)):
                self.parallel += DT
            for j in jobs:
                a = j.arm
                phase = phases[a][k]
                if speed and phase=='tare' and phases[a][k-1]=='descend':
                    # The fingers now occlude the part. Fuse belt travel since
                    # the last visible frame into the final intercept estimate.
                    elapsed = (k+1)*DT
                    residual = self.travel-travel_at_scan+speed*DT - j.part.vx*elapsed
                    if abs(residual)>.003:
                        raise RuntimeError('stale interception')
                    self.log('refresh',uid=j.part.uid,residual_mm=1000*residual)
                    for l in range(k,min(k+400,len(path))):
                        future = (l+1)*DT
                        delta = (speed-j.part.vx)*future
                        if phases[a][l] in ('tare','close'):
                            p = j.part
                            xy = p.predict(p.time+future)+[delta*min(1.,(l-k)/80),0]
                            path[l,7*a:7*a+6] = ws.ik(a,[*xy,p.height()+.002],p.yaw)
                if phase=='close' and phases[a][k-1]=='tare':
                    predicted = j.part.xy + [self.travel-travel_at_scan,0.]
                    self.log('intercept',arm=a,uid=j.part.uid,xy=predicted.tolist(),speed=speed)
                if phase=='lift' and phases[a][k-1]=='close' and states[a]!='contact':
                    failed.add(a)
                    self.log('no grip',arm=a,state=states[a])
                if a in failed or (j.miss and phase=='close'):
                    self.d.ctrl[a*7+6] = OPEN
            self.tick(speed)
            for j in jobs:
                a = j.arm
                phase = phases[a][k]
                # Offline audit only. Original queue is numbered front to back.
                if phase in ('hold','transport') and len(self.expected)==7:
                    z = self.d.body(f'cube{j.part.uid}').xpos[2]
                    rec = records[a]
                    if phase=='hold' and z>.085:
                        rec['lifted'] = True
                    if rec['lifted'] and z<.080:
                        rec['dropped'] = True
                if phase not in Monitor._phases or a in failed:
                    continue
                touch,raw,world,gap,accel,force = self.readers[a].read()
                mon = monitors[a]
                states[a] = mon.update(self.d.time,phase,touch,force,gap)
                if k%10==0:
                    self.trace.append([round(self.d.time,4),a,phase,states[a],*touch,world[2],mon.filtered_wrench[2]])
                if states[a] in ('dropped','invalid','overload'):
                    raise RuntimeError(f'{a} {phase} {states[a]} t={self.d.time:.3f} f={mon.filtered_wrench.round(3)} gap={gap}')
                if k+1<len(path) and phases[a][k+1]!=phase:
                    if phase in ('hold','release') and states[a]!=dict(hold='stable',release='released')[phase]:
                        raise RuntimeError(f'{a} {phase} {states[a]} f={mon.filtered_wrench.round(3)}')
        for j in jobs:
            uid = j.part.uid
            self.book.release(uid,(1-j.part.color,j.slot))
            if j.arm in failed:
                self.misses += 1
                continue
            self.count[1-j.part.color] += 1
            self.success.add(uid)
            del self.pending[uid]

    def choose(self):
        jobs = []
        for a in range(2):
            eligible = [p for p in self.pending.values() if p.color==1-a and
                        .028 <= (2*a-1)*p.xy[0] <= .325]
            if eligible:
                p = max(eligible,key=lambda p:p.xy[0])
                jobs.append(Job(a,p,self.count[a]))
        return jobs

    def feed_distance(self):
        # Move toward the midpoint of the two leading reachable windows.
        # The leading blue may never be carried past its last safe pick.
        blue,red = [max((p.xy[0] for p in self.pending.values() if p.color==c),
                        default=-np.inf) for c in (1,0)]
        if not np.isfinite(blue):
            return .18-red
        if not np.isfinite(red) or blue>red:
            return -.14-blue
        return min(-.044-blue,.24-red,-(blue+red)/2)

    def sort(self):
        self.idle(.18)
        self.scan(True)
        while self.pending:
            dist = self.feed_distance()
            if dist>.004:
                self.phase = 'index'
                self.idle(dist/.10,.10)
                self.phase = 'inspect'
                self.idle(.12)
                self.scan()
            jobs = self.choose()
            if jobs:
                self.execute(jobs)
                if self.misses>1:
                    raise RuntimeError('retry limit')
            else:
                raise RuntimeError('missed window')
            self.scan()
        return self.verify()

    def verify(self):
        for _ in range(3):
            self.idle(.06)
            belt,slots = self.cam.read(self.d)
            pose = self.cam.bin_pose()
            if (pose is None or belt or len(slots)!=7 or self.book.ids or len(self.success)!=7 or
                    any(not fits(p,a,pose.center,pose.yaw) for (a,i),p in slots.items()) or
                    sorted(p.color for p in slots.values())!=sorted(self.expected.values()) or
                    any(r.read()[3]<.05 for r in self.readers)):
                self.log('reject',slots=list(slots),belt=len(belt))
                return False
        return True


if __name__=='__main__':
    import sys
    cell = Cell(int(sys.argv[1]) if len(sys.argv)>1 else 7)
    try:
        print(cell.sort(),cell.d.time,cell.parallel)
    finally:
        print(cell.events[-6:],cell.phase)
        cell.cam.close()
