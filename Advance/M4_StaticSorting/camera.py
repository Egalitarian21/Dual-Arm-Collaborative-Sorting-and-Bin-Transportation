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
        self.r = mj.Renderer(m,720,1280)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[3:] = 0
        self.opt.sitegroup[:] = 0

    def close(self):
        self.r.close()

    def frame(self,d):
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
        return image,depth

    def read(self,d,bin_y=0.,bin_x=0.):
        image,depth = self.frame(d)
        r,g,b = image.astype(np.int16).transpose(2,0,1)
        v,u = np.nonzero(((r-g>65)&(r-b>65))|((b-r>65)&(b-g>45)))
        z = self.cam.pos[2]-depth[v,u]
        xy = (np.stack((u,v),axis=1)-self.origin)*[1,-1]*depth[v,u,None]/self.f
        def fit(points,size,c):
            if len(points)<80:
                return None
            center,yaw,extent = oriented_box(points)
            error = np.max(abs(extent-size[:2]))
            if error > .0045:
                return None
            return Part(c,center,size,yaw,float(1-error/.01),float(d.time))
        belt,slots = [],{}
        for size in ws.PARCEL_SIZES:
            for c in range(2):
                mask = (b[v,u]>r[v,u])==c
                flat = abs(z-size[2])<.00065
                candidates = xy[mask & flat & (abs(xy[:,1]-ws.IN_Y)<.085)]
                for idx in groups(candidates[:,0],.011):
                    p = fit(candidates[idx],size,c)
                    if p:
                        belt.append(p)
                inside = xy[mask & (abs(z-size[2]-ws.FLOOR)<.001)]
                for a in range(2):
                    for i,slot in enumerate(ws.SLOTS[a]):
                        delta = inside-slot-[bin_x,bin_y]
                        p = fit(inside[(abs(delta[:,0])<.034)&(abs(delta[:,1])<.042)],size,c)
                        if p:
                            slots[a,i] = p
        return sorted(belt,key=lambda p:-p.xy[0]),slots

    def handles(self):
        # Use only the horizontal gold handle tops, excluding the belt stripes.
        r,g,b = self.image.astype(np.int16).transpose(2,0,1)
        v,u = np.nonzero((r>b+75)&(g>b+30)&(abs(self.cam.pos[2]-self.depth-.09)<.012))
        points = (np.stack((u,v),axis=1)-self.origin)*[1,-1]*self.depth[v,u,None]/self.f
        if len(points)<160:
            return None
        x = points[:,0]
        left,right = points[x<x.min()+.055],points[x>x.max()-.055]
        if min(len(left),len(right))<70 or abs(np.ptp(x)-.372)>.012:
            return None
        return (left.mean(axis=0)+right.mean(axis=0))/2


def fits(p,side,origin=(0,0)):
    x,y = p.xy-origin
    cs,sn = abs(np.cos(p.yaw)),abs(np.sin(p.yaw))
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
