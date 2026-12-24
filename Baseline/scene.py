"""Adapt the BSD-licensed Menagerie ALOHA 2 MJCF in memory."""
from pathlib import Path
from math import atan2, hypot, pi, acos, sin, cos
from xml.etree import ElementTree as ET
import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
ARMS = ('left','right')
BASE = .49
HOME = np.array([[-.28,.20,.145],[.28,.20,.145]])
CENTER = np.array([0.,.05])
BINS = [np.array([[s*x,y] for y in (-.265,-.165) for x in (.32,.215)]) for s in (-1,1)]
RGB = ['.92 .045 .036 1', '.018 .24 .96 1']
DT = .002
PARCEL_SIZES = np.array([[40, 26, 30], [48, 32, 36], [56, 38, 42]]) / 1000


def parcel_layout(seed):
    """Shuffle all three sizes independently of source positions and faults."""
    rng = np.random.default_rng([seed, 731])
    sizes = PARCEL_SIZES[rng.permutation([0, 0, 1, 1, 1, 2, 2])]
    return sizes, rng.uniform(-pi/2, pi/2, 7)


def coords(x):
    return ' '.join(map(str,x))

def ik(a,p,yaw=0.):
    # Vertical tool. Solve the shoulder/elbow triangle in the yaw plane.
    x,y,z=p
    s=1-2*a
    x,y=s*x+BASE,s*y
    r=hypot(x,y)
    h=z+.069744+.133-.12705
    A,B=hypot(.3,.05955),.3
    t=acos((r*r+h*h-A*A-B*B)/(2*A*B))
    offset=atan2(.3,.05955)
    sh=offset-atan2(h,r)-atan2(B*sin(t),A+B*cos(t))
    el=t-offset
    w=atan2(y,x)
    return [w,sh,el,0.,pi/2-sh-el,w-yaw]

def layout(seed):
    rng=np.random.default_rng(seed)
    slots=np.array([[s*x,y] for s in (-1,1) for x in (.24,.115) for y in (-.045,.085)])
    rng.shuffle(slots[:4])
    rng.shuffle(slots[4:])
    return slots[:7]+rng.uniform(-.014,.014,(7,2))

def model(parcel_seed=None):
    src=ROOT/'aloha'
    root=ET.parse(src/'aloha.xml').getroot()
    root.find('compiler').set('meshdir',(src/'assets').as_posix())
    for inc in root.findall('include'):
        root.remove(inc)
    root.append(ET.parse(src/'joint_position_actuators.xml').getroot().find('actuator'))
    root.find('option').attrib.update(timestep=str(DT),integrator='implicitfast',impratio='12',iterations='35',tolerance='1e-8')
    root.find("asset/material").set("rgba",".19 .24 .30 1")
    asset = root.find('asset')
    ET.SubElement(asset, 'material', name='arm_shell', rgba='.74 .79 .83 1',
                  specular='.30', shininess='.34')
    ET.SubElement(asset, 'texture', name='tiles', type='2d', builtin='checker',
                  rgb1='.25 .30 .36', rgb2='.27 .32 .38', width='128', height='128')
    ET.SubElement(asset, 'material', name='floor', texture='tiles', texrepeat='60 60')
    world=root.find('worldbody')
    # Tune servo gains for trajectory tracking with gravity compensation.
    for c,k,d in zip(['waist','shoulder','elbow','forearm_roll','wrist_angle','wrist_rotate'],
                     [900,1400,1050,300,210,75],[10,44,34,10,4,1.3]):
        default=root.find(f".//default[@class='{c}']")
        default.find('position').set('kp',str(k))
        default.find('joint').attrib.update(damping=str(d),frictionloss='0')
    for b in world.iter('body'):
        b.set('gravcomp','1')
        if b.get('name','').endswith(('/upper_arm_link','/upper_forearm_link','/wrist_link')):
            for g in b.findall("geom[@class='visual']"):
                g.set('material', 'arm_shell')
    for i,arm in enumerate(ARMS):
        world.find(f".//body[@name='{arm}/base_link']").set('pos',coords([(2*i-1)*BASE,0,0]))
        world.find(f".//site[@name='{arm}/gripper']").set('pos','.133 0 0')
        for f,side in enumerate(ARMS):
            link=world.find(f".//body[@name='{arm}/{side}_finger_link']")
            for g in link.findall('geom'):
                if g.get('class')!='visual':
                    link.remove(g)
            # Rectangular rubber contact pads in the local finger frames.
            s=1-2*f
            ET.SubElement(link,'geom',name=f'{arm}/pad{f}',type='box',size='.010 .014 .004',
                          pos=coords([.01416,-s*.07684,.0229]),mass='0',rgba='.16 .21 .26 1',
                          friction='1.6 .005 .0002',condim='4',solref='.005 1',solimp='.96 .99 .001')
    visual=ET.SubElement(root,'visual')
    ET.SubElement(visual,'global',offwidth='1600',offheight='1200')
    ET.SubElement(visual,'quality',shadowsize='2048',offsamples='4')
    ET.SubElement(visual,'headlight',ambient='.45 .45 .46',diffuse='.58 .58 .58',specular='.2 .2 .2')
    ET.SubElement(world,'light',pos='-.45 -.5 1.6',dir='.28 .3 -1',diffuse='.43 .42 .40',specular='.3 .3 .3')
    ET.SubElement(world,'camera',name='main',pos='0 -1.21 1.23',xyaxes='1 0 0 0 1.11 1.21',fovy='36')
    ET.SubElement(world,'camera',name='top',pos='0 0 1.52',fovy='35')
    ET.SubElement(world,'camera',name='close',pos='0 -.54 .36',xyaxes='1 0 0 0 .26 .59',fovy='31')
    ET.SubElement(world,'camera',name='cover',pos='-.94 -1.24 1.08',xyaxes='1 -.72 0 .42 .57 1.16',fovy='39')
    def box(p,half,color,physical=False):
        ET.SubElement(world,'geom',type='box',size=coords(half),pos=coords(p),rgba=color,
                    contype=str(int(physical)),conaffinity=str(int(physical)),solref='.006 1')
    box([0,0,-.028],[.635,.375,.028],'.58 .64 .68 1',True)
    box([0,0,-.071],[.62,.36,.016],'.16 .21 .28 1')
    ET.SubElement(world,'geom',type='plane',pos='0 0 -.77',size='4 4 .02',
                  material='floor',contype='0',conaffinity='0')
    # Warehouse shelving beyond the arm workspace, outside the movable scene.
    for x in (-1.1, -.55, 0, .55, 1.1):
        box([x,.94,-.12],[.016,.15,.65],'.18 .27 .34 1')
    for z in (-.57, -.21, .15, .51):
        box([0,.94,z],[1.12,.16,.015],'.74 .40 .14 1')
        for j in range(8):
            height = (.09, .12, .08)[j%3]
            x = (j-3.5)*.275
            box([x,.94,z+.015+height],[.103,.128,height],'.61 .44 .29 1')
            box([x,.81,z+.02+height],[.013,.002,height],'.77 .61 .42 1')
    for x in (-.60, .60):
        box([x,0,.0002],[.003,.34,.0002],'.24 .32 .39 1')
    for x in (-.06, .06):
        for y in np.arange(-.32,.33,.035):
            box([x,y,.0001],[.0015,.010,.0001],'.8 .52 .15 1')
    for s in (-1,1):
        for t in (-1,1):
            box([s*.56,t*.32,-.425],[.024,.024,.34],'.21 .28 .33 1')
        for x in (.24,.115):
            for y in (-.045,.085):
                box([s*x,y,.0001],[.048,.048,.0001],'.57 .64 .69 1')
    for a,col in enumerate(['.97 .55 .52 1','.38 .69 .98 1']):
        x=(2*a-1)*.2675
        box([x,-.215,.0002],[.106,.102,.0002],RGB[a])
        for u,v in BINS[a]:
            box([u,v,.0004],[.0495,.047,.0002],col)
    box([*CENTER,.0002],[.06,.06,.0002],'.92 .52 .036 1')
    box([*CENTER,.0004],[.054,.054,.0002],'1 .82 .39 1')
    sizes = np.full((7, 3), .036) if parcel_seed is None else parcel_layout(parcel_seed)[0]
    for i,xy in enumerate(layout(0)):
        half = sizes[i] / 2
        b=ET.SubElement(world,'body',name=f'cube{i}',pos=coords([*xy,half[2]+.0002]))
        ET.SubElement(b,'freejoint')
        ET.SubElement(b,'geom',name=f'color{i}',type='box',size=coords(half),mass='.04',
                      rgba=RGB[int(i>=3)],condim='4',solref='.005 1',friction='1 .003 .0001')
        # Tape and shipping label are visual only. Scale them with the collision box.
        x, y, z = half
        for pos,size,rgba in [
                (coords([0,0,z+.00005]),coords([.0028,y,.00006]),'.84 .67 .46 1'),
                (coords([0,-y-.00005,0]),coords([.0028,.00006,z]),'.84 .67 .46 1'),
                (coords([x*4/9,-y*5/18,z+.0001]),coords([.004,y*7/18,.0001]),'.95 .95 .91 1')]:
            ET.SubElement(b,'geom',type='box',pos=pos,size=size,mass='0',rgba=rgba,
                          contype='0',conaffinity='0')
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))

def initialize(m,seed,yaws=None):
    d=mj.MjData(m)
    for a in range(2):
        d.qpos[8*a:8*a+8]=[*ik(a,HOME[a]),.037,.037]
        d.ctrl[7*a:7*a+7]=[*ik(a,HOME[a]),.037]
    for i,xy in enumerate(layout(seed)):
        d.qpos[16+7*i:18+7*i]=xy
        if yaws is not None:
            angle = yaws[i]/2
            d.qpos[19+7*i:23+7*i] = [cos(angle), 0, 0, sin(angle)]
    mj.mj_forward(m,d)
    return d




