"""Top RGB-D measurements in the calibrated workstation frame."""
import sys
from pathlib import Path
from dataclasses import dataclass

import mujoco as mj
import numpy as np

ADV = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ADV/'M2_ForceFeedback'))
from sensors import ws, build, Reader
from feedback import Monitor
sys.path.insert(0,str(ws.ROOT))
from vision import oriented_box, groups


def axes(yaw):
    c,s = np.cos(yaw),np.sin(yaw)
    return np.array([[c,s],[-s,c]])


@dataclass
class BinPose:
    """One synchronized RGB-D estimate in metres, radians and simulation seconds."""
    center: np.ndarray
    yaw: float
    grips: np.ndarray
    time: float

    def to_world(self,local_xy):
        return np.asarray(local_xy) @ axes(self.yaw) + self.center

    def to_local(self,world_xy):
        return (np.asarray(world_xy)-self.center) @ axes(self.yaw).T


@dataclass
class Part:
    color: int
    xy: np.ndarray
    size: np.ndarray
    yaw: float
    score: float
    time: float
    uid: int = -1
    vx: float = 0.

    def predict(self, t):
        return self.xy + [self.vx*(t-self.time),0]

    def height(self):
        return self.size[2]/2


class Camera:
    def __init__(self,m):
        self.cam = m.camera('top')
        self.time = None
        # Use one sample per RGB-D pixel. Multisampled edges can leave
        # phantom obstacles after back-projection and robot masking.
        samples = m.vis.quality.offsamples
        try:
            m.vis.quality.offsamples = 0
            self.r = mj.Renderer(m,720,1280)
        finally:
            # Keep the original antialiasing for demo and viewer renderers.
            m.vis.quality.offsamples = samples
        self.opt = mj.MjvOption()
        self.opt.geomgroup[3:] = 0
        self.opt.sitegroup[:] = 0

    def close(self):
        self.r.close()

    def frame(self,d):
        self.time = None
        self.r.update_scene(d,camera='top',scene_option=self.opt)
        image = self.r.render()
        self.r.enable_depth_rendering()
        try:
            depth = self.r.render()
        finally:
            self.r.disable_depth_rendering()
        h,w = depth.shape
        self.f = h/(2*np.tan(np.deg2rad(self.cam.fovy[0])/2))
        self.origin = np.array([(w-1)/2,(h-1)/2])
        self.image = image
        self.depth = depth
        self.time = float(d.time)
        return image,depth

    def _xy(self,v,u):
        """The fixed top camera's x/y axes coincide with workstation x/y."""
        pixels = (np.column_stack((u,v))-self.origin)*[1,-1]
        return self.cam.pos[:2]+pixels*self.depth[v,u,None]/self.f

    def bin_pose(self):
        """Require two complete, consistent handle tops in the latest frame."""
        if self.time is None:
            return None
        # Workstation handle dimensions. The grasp centre is halfway down the bar.
        face = np.array([.032,.022])
        half_height = .021
        r,g,b = self.image.astype(np.int16).transpose(2,0,1)
        v,u = np.nonzero((r>b+75)&(g>b+30))
        heights = self.cam.pos[2]-self.depth[v,u]
        # Exclude belt markings while allowing the handle to rise during lift.
        mask = (heights>.070)&(heights<.140)
        if not np.any(mask):
            return None
        v,u,z = v[mask],u[mask],heights[mask]
        xy = self._xy(v,u)
        faces = []
        for col in groups(xy[:,0],.004):
            for row in groups(xy[col,1],.004):
                idx = col[row]
                # Reject the visible sides. Each pixel represents a square on
                # the horizontal top plane, with area determined by its depth.
                top = np.median(z[idx])
                flat = idx[abs(z[idx]-top)<.0008]
                area = np.sum((self.depth[v[flat],u[flat]]/self.f)**2)
                if not .88 < area/np.prod(face) < 1.14:
                    continue
                center,yaw,extent = oriented_box(xy[flat])
                if np.max(abs(extent-face)) < .003:
                    faces.append((center,yaw,top))
        if len(faces)!=2:
            return None
        (left,angle_l,z_l),(right,angle_r,z_r) = faces  # groups orders by x
        delta = right-left
        yaw = float(np.arctan2(delta[1],delta[0]))
        if (abs(np.linalg.norm(delta)-2*ws.HANDLE_X)>.0025 or abs(z_l-z_r)>.004
                or any(abs(np.sin(angle-yaw))>.12 for angle in (angle_l,angle_r))):
            return None
        # Rigid two-point fit removes pixel-scale errors in the separation,
        # which would otherwise create unwanted tension between the wrists.
        center = (left+right)/2
        ends = center + np.array([[-1.],[1.]])*ws.HANDLE_X*axes(yaw)[0]
        grips = np.column_stack((ends,np.array([z_l,z_r])-half_height))
        return BinPose(center,yaw,grips,self.time)

    def rim_matches(self,pose):
        """Check the locked grip reference against visible edges at descent."""
        if self.time is None or self.time < pose.time:
            return False
        top = pose.grips[:,2].mean()-ws.HANDLE_Z+.060
        v,u = np.nonzero(abs(self.cam.pos[2]-self.depth-top)<.0008)
        x,y = pose.to_local(self._xy(v,u)).T
        # The central divider fixes lateral position. Check both halves of
        # each long rim independently to catch translation and rotation.
        divider = x[(abs(x)<.010)&(abs(y)<.065)]
        if len(divider)<100 or abs(np.median(divider))>.002:
            return False
        for edge in (-.0875,.0875):
            for side in (-1,1):
                strip = y[(side*x>.025)&(side*x<.100)&(abs(y-edge)<.010)]
                if len(strip)<50 or abs(np.median(strip)-edge)>.002:
                    return False
        return True

    def read(self,d,bin_y=0.,bin_x=0.):
        """Legacy bin_y/bin_x arguments are ignored. Only observed slots count."""
        image,depth = self.frame(d)
        pose = self.bin_pose()
        r,g,b = image.astype(np.int16).transpose(2,0,1)
        v,u = np.nonzero(((r-g>65)&(r-b>65))|((b-r>65)&(b-g>45)))
        z = self.cam.pos[2]-depth[v,u]
        xy = self._xy(v,u)
        def fit(points,size,c):
            if len(points)<80:
                return None
            center,yaw,extent = oriented_box(points)
            error = np.max(abs(extent-size[:2]))
            if error > .0045:
                return None
            return Part(c,center,size,yaw,float(1-error/.01),self.time)
        belt,slots = [],{}
        if pose is not None:
            floor = pose.grips[:,2].mean()-ws.HANDLE_Z+ws.FLOOR
        for size in ws.PARCEL_SIZES:
            for c in range(2):
                mask = (b[v,u]>r[v,u])==c
                flat = abs(z-size[2])<.00065
                candidates = xy[mask & flat & (abs(xy[:,1]-ws.IN_Y)<.085)]
                for idx in groups(candidates[:,0],.011):
                    p = fit(candidates[idx],size,c)
                    if p:
                        belt.append(p)
                if pose is None:
                    continue
                inside = xy[mask & (abs(z-size[2]-floor)<.001)]
                local = pose.to_local(inside)
                for a in range(2):
                    for i,slot in enumerate(ws.SLOTS[a]):
                        delta = local-slot
                        p = fit(inside[(abs(delta[:,0])<.034)&(abs(delta[:,1])<.042)],size,c)
                        if p:
                            slots[a,i] = p
        return sorted(belt,key=lambda p:-p.xy[0]),slots

    def handles(self):
        pose = self.bin_pose()
        return None if pose is None else pose.center


def fits(p,side,origin=(0,0),yaw=0.):
    x,y = (p.xy-origin) @ axes(yaw).T
    cs,sn = abs(np.cos(p.yaw-yaw)),abs(np.sin(p.yaw-yaw))
    hx,hy = np.array([[cs,sn],[sn,cs]]) @ p.size[:2]/2
    return (p.color==1-side and .0025+hx < (2*side-1)*x < .140-hx
            and abs(y)+hy<.085)


if __name__=='__main__':
    for mode in ('sorting','loaded','dispatch'):
        m,d = build(7,mode)
        for i in range(100):
            ws.step(m,d)
        cam = Camera(m)
        parts,slots = cam.read(d,ws.OUT_Y if mode=='dispatch' else 0)
        print(mode,cam.handles(),len(slots),[(p.color,p.xy.round(3),round(p.yaw,2)) for p in parts])
        cam.close()
