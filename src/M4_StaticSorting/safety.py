"""Robot-only clearance from encoders and plans, with a separate contact audit."""
from xml.etree import ElementTree as ET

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


def _geometry_index(model):
    """Geometry indices are local to the model that produced them."""
    owners = np.zeros(model.ngeom,int)
    labels = []
    for i in range(model.ngeom):
        body = model.body(model.geom_bodyid[i]).name
        labels.append(model.geom(i).name or body)
        if model.geom_contype[i]:
            for a,arm in enumerate(ws.ARMS):
                if body.startswith(arm+'/'):
                    owners[i] = a+1
    return owners,labels


class Guard:
    def __init__(self,m):
        # The cell's geometry names and contact indices belong to the audit.
        self.owner,self.labels = _geometry_index(m)
        self.episodes = 0
        self.in_contact = False
        self.unexpected = set()

        # No bench, bin, belt, parcels or fixture in the kinematic model.
        root,_ = ws.robot()
        self.robot = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        self.current = mj.MjData(self.robot)
        self.future = mj.MjData(self.robot)
        self.scene = None
        self.encoders = np.array([m.sensor('encoder/'+self.robot.joint(i).name).adr[0]
                                  for i in range(self.robot.njnt)])
        owners,self.robot_labels = _geometry_index(self.robot)
        self.left,self.right = (np.where(owners==i)[0] for i in (1,2))
        radii = self.robot.geom_rbound
        self.rad = radii[self.left,None]+radii[self.right]
        self.tips = [self.robot.site(arm+'/gripper').id for arm in ws.ARMS]
        self.minimum = float('inf')
        self.pair = ()
        self.checks = 0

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
            dist = mj.mj_geomDistance(self.robot,d,u,v,best,None)
            # GJK can return a spurious zero for separated, parallel meshes.
            # A separating sphere bound is conclusive in that case.
            if dist<.06:
                # Project local bounding boxes into world axes for a second
                # independent separating bound on long, narrow links.
                ids = [u,v]
                mat = d.geom_xmat[ids].reshape(2,3,3)
                bounds = self.robot.geom_aabb[ids]
                centers = d.geom_xpos[ids]+(mat@bounds[:,:3,None])[:,:,0]
                size = (abs(mat)@bounds[:,3:,None])[:,:,0]
                dist = max(dist,float(np.max(abs(centers[0]-centers[1])-size.sum(axis=0))))
            dist = max(float(lower[i,j]),dist)
            if dist < best:
                best,pair = dist,(self.robot_labels[u],self.robot_labels[v])
        if save and best<self.minimum and pair:
            self.minimum,self.pair = float(best),pair
        return best

    def contacts(self,d,phase='sorting'):
        """Score physical contacts for reporting only, outside the controller."""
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
        """Update a separate FK state from the sixteen joint encoders."""
        measured = d.sensordata[self.encoders]
        if not np.isfinite(measured).all():
            raise RuntimeError('protective stop: invalid joint encoder')
        self.current.qpos[:] = measured
        mj.mj_fwdPosition(self.robot,self.current)
        if self.distance(self.current,min(.6,self.minimum+.001),True)<.015:
            raise RuntimeError('protective stop: arm gap below 15 mm')

    def predict(self,d,plan):
        """Evaluate command FK against the latest externally supplied scene."""
        if self.scene is not None:
            self.scene.check_time(d.time)
        if not len(plan) or not np.isfinite(plan).all():
            raise RuntimeError('invalid joint plan')
        f = self.future
        margin = 1.
        previous = None
        i = 0
        while True:
            command = plan[i].reshape(2,7)
            for a in range(2):
                f.qpos[a*8:a*8+6] = command[a,:6]
                f.qpos[a*8+6:a*8+8] = command[a,6]
            mj.mj_fwdPosition(self.robot,f)
            self.checks += 1
            if self.scene is not None and self.scene.blocked(f,i):
                return -1.
            gap = self.distance(f,.24)
            # Reserve distance for response latency and braking, refine near crossings.
            tips = f.site_xpos[self.tips]
            separation = np.linalg.norm(tips[0]-tips[1])
            speed = 0 if previous is None else max(0,(previous-separation)/(stride*ws.DT))
            margin = min(margin,gap-.012*speed-speed**2/16)
            if margin < .03 or i==len(plan)-1:
                return float(margin)
            previous = separation
            stride = 2 if gap<.10 else 6 if gap<.18 else 15
            i = min(len(plan)-1,i+stride)
