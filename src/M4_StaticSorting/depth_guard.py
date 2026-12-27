"""Measured workspace for the two-arm cell. No scene bodies or contact queries."""
import numpy as np
from camera import mj, ws


class DepthObstacle(RuntimeError):
    """A newly seen obstruction invalidates further motion."""


class DepthGuard:
    # All bounds are metres. One overhead pixel is ~1.3 mm at the bench.
    PITCH = .002
    ORIGIN = np.array([-.46, -.38])
    PERIOD = .20

    def __init__(self, robot):
        self.robot = robot
        self.preview = mj.MjData(robot)
        self.grid = np.zeros((460, 380), dtype=np.float32)
        self.time = None
        self.frames = self.tests = 0
        self.last_hit = None
        self.tips = [robot.site(arm+'/gripper').id for arm in ws.ARMS]
        # Include visual finger meshes for self-masking. For swept tests use the
        # CAD collision shapes, including the two rubber pads on each gripper.
        self.mask_ids = np.arange(robot.ngeom)
        self.ids = np.array([i for i in self.mask_ids if robot.geom_contype[i]
                             and not robot.body(robot.geom_bodyid[i]).name.endswith('/base_link')])
        self.bounds = robot.geom_aabb[self.ids]

    def check_time(self, now):
        if self.time is None or not 0 <= now-self.time <= self.PERIOD+ws.DT:
            raise RuntimeError('missing or stale depth map')

    def _cloud(self, cam, fk):
        depth = cam.depth[::2, ::2]
        if not np.isfinite(depth).all() or np.any(depth <= 0):
            raise RuntimeError('invalid depth frame')
        z = cam.cam.pos[2]-depth
        if np.count_nonzero(abs(z) < .003) < 1000:
            raise RuntimeError('workspace not visible')
        row, col = np.nonzero(z > .007)
        xy = (np.column_stack((2*col, 2*row))-cam.origin)*[1,-1]
        xy *= depth[row,col,None]/cam.f
        pts = np.column_stack((xy, z[row,col]))
        pts = pts[(abs(pts[:,0]) < .46) & (abs(pts[:,1]) < .38)]
        # Remove only 3D points inside the encoder-based robot envelope. A
        # 2D arm silhouette would also erase surfaces underneath a raised arm.
        for idx in self.mask_ids:
            r = fk.geom_xmat[idx].reshape(3,3)
            bounds = self.robot.geom_aabb[idx]
            center = fk.geom_xpos[idx]+r@bounds[:3]
            half = bounds[3:]+.003
            extent = abs(r)@half
            near = np.flatnonzero((abs(pts[:,0]-center[0]) <= extent[0]) &
                                  (abs(pts[:,1]-center[1]) <= extent[1]) &
                                  (abs(pts[:,2]-center[2]) <= extent[2]))
            if near.size:
                local = (pts[near]-center)@r
                pts = np.delete(pts,near[np.all(abs(local) <= half,axis=1)],axis=0)
        return pts

    def update(self, cam, fk, jobs=(), phases=None, bin_pose=None, lift=0.):
        """Fuse a fresh frame, masking intended contacts only within their envelope."""
        pts = self._cloud(cam, fk)
        for j in jobs:
            p = j.part
            phase = phases[j.arm] if phases else 'approach'
            if phase in ('release','withdraw','return'):
                continue
            if phase in ('lift','hold','transport','lower'):
                tcp = fk.site_xpos[self.tips[j.arm]]
                # Mask only material moving at the height of a carried parcel.
                radius = np.linalg.norm(p.size[:2])/2+.004
                own = ((np.linalg.norm(pts[:,:2]-tcp[:2],axis=1) <= radius) &
                       (abs(pts[:,2]-tcp[2]) <= p.height()+.006))
            else:
                c,s = np.cos(p.yaw),np.sin(p.yaw)
                xy = (pts[:,:2]-p.predict(cam.time)) @ np.array([[c,-s],[s,c]])
                own = np.all(abs(xy) <= p.size[:2]/2+.004,axis=1) & (pts[:,2] <= p.size[2]+.003)
            pts = pts[~own]
        if bin_pose is not None:
            # The bin is the payload. Only remove points inside its measured
            # footprint and below the corresponding rim / handle height.
            x,y = abs(bin_pose.to_local(pts[:,:2])).T
            z = pts[:,2]
            own = ((x < .149) & (y < .094) & (z < .065+lift)) | (
                (x >= .140) & (x < .191) & (y < .016) & (z < .095+lift))
            pts = pts[~own]
        self.grid.fill(0)
        ix,iy = ((pts[:,:2]-self.ORIGIN)/self.PITCH).astype(int).T
        np.maximum.at(self.grid,(ix,iy),pts[:,2])
        self.high = float(self.grid.max())
        self.time = cam.time
        self.frames += 1
        self.last_hit = None

    def _region(self, xy, half):
        a,b = ((xy-half-self.ORIGIN)/self.PITCH).astype(int).clip(0, self.grid.shape)
        c,d = (np.ceil((xy+half-self.ORIGIN)/self.PITCH)).astype(int).clip(0, self.grid.shape)
        return self.grid[a:c,b:d], np.array([a,b])

    def require_corridor(self, pose):
        """Sweep the tote and handle envelopes to the known downstream stop."""
        x,y = pose.center
        end = ws.OUT_Y
        yaw = abs(np.sin(pose.yaw))
        for width,length in ((.145+.09*yaw,.09+.145*yaw),(.186,.011+.186*yaw)):
            patch,_ = self._region(np.array([x/2,(y+end)/2]),
                                   np.array([width+abs(x)/2,length+abs(y-end)/2])+.004)
            if patch.max(initial=0.) > .007:
                raise DepthObstacle('depth obstacle in bin corridor')

    def blocked(self, fk, index):
        """Test projected link boxes against measured height columns."""
        self.tests += 1
        rot = fk.geom_xmat[self.ids].reshape(-1,3,3)
        centers = fk.geom_xpos[self.ids]+(rot@self.bounds[:,:3,None])[:,:,0]
        half = (abs(rot)@self.bounds[:,3:,None])[:,:,0]
        bottom = centers[:,2]-half[:,2]-.002
        for k in np.flatnonzero(bottom < self.high):
            patch, offset = self._region(centers[k,:2],half[k,:2]+.002)
            if not patch.size or patch.max() <= max(0.,bottom[k]):
                continue
            # Pads can turn diagonally beside a slot. Reject empty corners of
            # their axis-aligned projection with a local rectangle test.
            idx = self.ids[k]
            name = self.robot.geom(idx).name
            if '/pad' in name:
                uv = np.argwhere(patch > max(0.,bottom[k]))
                xy = (offset+uv+.5)*self.PITCH+self.ORIGIN-centers[k,:2]
                axes = np.flatnonzero(abs(rot[k,2]) < .5)
                projected = xy @ rot[k,:2][:,axes]
                if not np.any(np.all(abs(projected) <= self.bounds[k,3:][axes]+.001,axis=1)):
                    continue
            self.last_hit = dict(sample=int(index),link=name or self.robot.body(
                self.robot.geom_bodyid[idx]).name,xyz=centers[k].round(4).tolist(),
                top_mm=round(float(patch.max())*1000,2))
            return True
        return False

    def lookahead(self, plan, start):
        """Recheck the next 240 ms on the newest camera frame during sorting."""
        for i in range(start, min(len(plan),start+round(.24/ws.DT)), 8):
            q = plan[i].reshape(2,7)
            joints = self.preview.qpos.reshape(2,8)
            joints[:,:6] = q[:,:6]
            joints[:,6:] = q[:,6:]
            mj.mj_fwdPosition(self.robot,self.preview)
            if self.blocked(self.preview,i):
                raise DepthObstacle(f'depth obstacle during motion: {self.last_hit}')
