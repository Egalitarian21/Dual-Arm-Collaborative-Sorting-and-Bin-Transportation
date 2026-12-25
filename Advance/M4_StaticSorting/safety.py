"""Joint-space lookahead, geometric clearance checks and online contact audit."""
from camera import mj,np,ws


class Reservations:
    def __init__(self):
        self.ids,self.slots = set(),set()

    def claim(self,track,slot):
        if track in self.ids or slot in self.slots:
            return False
        self.ids.add(track)
        self.slots.add(slot)
        return True

    def release(self,track,slot):
        self.ids.remove(track)
        self.slots.remove(slot)


class Guard:
    def __init__(self,m):
        self.m = m
        self.future = mj.MjData(m)
        self.owner = np.zeros(m.ngeom,int)
        self.labels = []
        self.episodes = 0
        self.in_contact = False
        self.minimum = float('inf')
        self.pair = ()
        self.checks = 0
        self.unexpected = set()
        for i in range(m.ngeom):
            body = m.body(m.geom_bodyid[i]).name
            self.labels.append(m.geom(i).name or body)
            if m.geom_contype[i]:
                for a,arm in enumerate(ws.ARMS):
                    if body.startswith(arm+'/'):
                        self.owner[i] = a+1
        self.left,self.right = (np.where(self.owner==i)[0] for i in (1,2))
        self.rad = m.geom_rbound[self.left,None]+m.geom_rbound[self.right]

    def distance(self,d,limit=.6,save=False):
        # Bounding spheres (zero-length capsules) reject distant pairs.
        delta = d.geom_xpos[self.left,None,:]-d.geom_xpos[self.right]
        lower = np.sqrt(np.einsum('ijk,ijk->ij',delta,delta))-self.rad
        best = limit
        pair = ()
        for i,j in zip(*np.where(lower<limit)):
            if lower[i,j] >= best:
                continue
            u,v = self.left[i],self.right[j]
            dist = mj.mj_geomDistance(self.m,d,u,v,best,None)
            # GJK can return a spurious zero for separated, parallel meshes.
            # A separating sphere bound is conclusive in that case.
            if dist<.06:
                # Project local bounding boxes into world axes for a second
                # independent separating bound on long, narrow links.
                ids = [u,v]
                mat = d.geom_xmat[ids].reshape(2,3,3)
                bounds = self.m.geom_aabb[ids]
                centers = d.geom_xpos[ids]+(mat@bounds[:,:3,None])[:,:,0]
                size = (abs(mat)@bounds[:,3:,None])[:,:,0]
                dist = max(dist,float(np.max(abs(centers[0]-centers[1])-size.sum(axis=0))))
            dist = max(float(lower[i,j]),dist)
            if dist < best:
                best,pair = dist,(self.labels[u],self.labels[v])
        if save and best<self.minimum and pair:
            self.minimum,self.pair = float(best),pair
        return best

    def contacts(self,d,phase='sorting'):
        pairs = d.contact.geom
        owners = self.owner[pairs]
        cross = bool(np.any(owners[:,0]*owners[:,1]==2))
        self.episodes += int(cross and not self.in_contact)
        self.in_contact = cross
        for i in np.flatnonzero((owners[:,0]>0) != (owners[:,1]>0)):
            u,v = pairs[i]
            if self.owner[v]:
                u,v = v,u
            src,dst = self.labels[u],self.labels[v]
            if '/pad' in src and (dst.startswith('color') or
                                  phase=='carry' and dst==src.split('/')[0]+'_handle'):
                continue
            self.unexpected.add((src,dst))
        return cross

    def observe(self,d,phase='sorting'):
        if self.contacts(d,phase):
            raise RuntimeError('arm collision')
        if self.unexpected:
            raise RuntimeError(f'unplanned contact: {self.unexpected}')
        if self.distance(d,min(.6,self.minimum+.001),True)<.015:
            raise RuntimeError('protective stop: arm gap below 15 mm')

    def predict(self,d,plan):
        """Sample the synchronized planned commands. No writes to live physics."""
        f = self.future
        f.qpos[:] = d.qpos
        f.qvel[:] = 0
        margin = 1.
        previous = None
        i = 0
        while True:
            command = plan[i].reshape(2,7)
            for a in range(2):
                f.qpos[a*8:a*8+6] = command[a,:6]
                f.qpos[a*8+6:a*8+8] = command[a,6]
            mj.mj_fwdPosition(self.m,f)
            self.checks += 1
            # Predict collisions with fixed obstacles and bin walls, including
            # links above the fingers. Moving parcels are checked online.
            for u,v in f.contact.geom:
                if self.owner[v]:
                    u,v = v,u
                if self.owner[u] and not self.owner[v] and not self.labels[v].startswith('color'):
                    return -1.
            gap = self.distance(f,.24)
            # Reserve distance for response latency and braking, refine near crossings.
            tips = f.site_xpos[[self.m.site(arm+'/gripper').id for arm in ws.ARMS]]
            separation = np.linalg.norm(tips[0]-tips[1])
            speed = 0 if previous is None else max(0,(previous-separation)/(stride*ws.DT))
            margin = min(margin,gap-.012*speed-speed**2/16)
            if margin < .03 or i==len(plan)-1:
                return float(margin)
            previous = separation
            stride = 2 if gap<.10 else 6 if gap<.18 else 15
            i = min(len(plan)-1,i+stride)
