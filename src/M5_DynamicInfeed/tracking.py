"""Moving-belt RGB-D association and predictive interception."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'M4_StaticSorting'))
from sorting import Cell, Job, DT, TOTAL, np

CRUISE = .10
PICK_SPEED = .009


class MovingCell(Cell):
    def refresh(self,speed,measure=False):
        parts,slots = self.cam.read(self.d)
        if self.fault=='lost' and not self.lost and measure:
            parts = parts[1:]
        if len(parts)!=len(self.pending):
            self.lost += 1
            self.log('lost',seen=len(parts),expected=len(self.pending))
            self.phase = 'reacquire'
            self.idle(.12)
            parts,slots = self.cam.read(self.d)
            if len(parts)!=len(self.pending):
                raise RuntimeError('unresolved count mismatch')
            speed = 0.
            measure = False
        # The infeed is single file. Sort position is invariant between picks.
        old = sorted(self.pending.values(),key=lambda p:-p.xy[0])
        for p,prior in zip(parts,old):
            if p.color!=prior.color or not np.array_equal(p.size,prior.size):
                raise RuntimeError('ambiguous track')
            p.uid = prior.uid
            if measure:
                dt = p.time-prior.time
                measured = float((p.xy[0]-prior.xy[0])/dt)
                residual = measured-speed
                if abs(residual)>.008:
                    raise RuntimeError('velocity mismatch')
                p.vx = speed+.12*residual
            else:
                p.vx = speed
            self.pending[p.uid] = p
        return speed

    def sort(self):
        self.idle(.18)
        self.scan(True)
        while self.pending:
            if self.d.time>100 or self.misses>1:
                raise RuntimeError('time or retry limit')
            dist = self.feed_distance()
            self.phase = 'advance'
            if dist>.004:
                self.idle(dist/CRUISE,CRUISE)
            # Bound speed by each deadline, including worst-case serialized service.
            headroom = min((-.032 if p.color else .315)-(p.xy[0]+max(dist,0))
                           for p in self.pending.values())
            speed = min(PICK_SPEED,max(0.,headroom/(2*TOTAL*DT+.5)))
            self.idle(.10,speed)
            speed = self.refresh(speed)
            self.idle(.20,speed)
            speed = self.refresh(speed,True)
            jobs = self.choose()
            if not jobs:
                raise RuntimeError('deadline expired')
            for j in jobs:
                if self.fault=='miss' and not self.jobs and j is jobs[0]:
                    j.miss = True
                self.log('track',uid=j.part.uid,xy=j.part.xy.tolist(),vx=j.part.vx,
                         color=j.part.color,confidence=j.part.score,yaw=j.part.yaw,
                         size=j.part.size.tolist(),deadline=(float(((.015 if j.part.color else .34)
                         -j.part.xy[0])/j.part.vx) if j.part.vx>0 else None))
            self.execute(jobs,speed)
            if self.pending:
                self.refresh(speed)
            if self.misses>self.retries:
                self.retries += 1
                self.log('retry')
                self.phase = 'retry'
                self.idle(.15)
                self.refresh(0.)
        self.phase = 'inspect'
        return self.verify()


if __name__=='__main__':
    c = MovingCell(int(sys.argv[1]) if len(sys.argv)>1 else 7,
                   fault=sys.argv[2] if len(sys.argv)>2 else '')
    try:
        print(c.sort(),c.d.time,c.parallel,c.stops,c.misses,c.lost)
    finally:
        print(c.events[-4:],c.phase)
        c.cam.close()
