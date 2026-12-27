"""M1 physical workstation. Coordinates in metres, +X along the belts, +Y upstream."""
import argparse
import time
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import sys
from pathlib import Path

# Resolve shared robot assets independently of the caller's working directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from baseline.scene import (ROOT, ARMS, BASE, DT, PARCEL_SIZES, RGB, coords,
                            ik, parcel_layout)

IN_Y, OUT_Y = .235, -.245
FLOOR = .005
HANDLE_X, HANDLE_Z = .170, .069
HOME = np.array([[-.29, .055, .175], [.29, .055, .175]])
SLOTS = np.array([[(s*x, y) for x in (.037, .107) for y in (-.044, .044)]
                  for s in (-1, 1)])
PITCH = .090
STEEL = '.43 .52 .59 1'
DARK = '.09 .14 .19 1'
GOLD = '1 .56 .06 1'
SHELL = '.68 .76 .81 1'


def box(parent, name, pos, half, color, mass=None, visual=False):
    args = dict(name=name, type='box', pos=coords(pos), size=coords(half), rgba=color)
    if visual:
        args.update(contype='0', conaffinity='0', mass='0')
    else:
        args.update(solref='.006 1', friction='1 .003 .0001', condim='4')
        if mass is not None:
            args['mass'] = str(mass)
    return ET.SubElement(parent, 'geom', **args)


def robot():
    # Adapt the baseline robot setup without importing its table or handoff logic.
    src = ROOT / 'aloha'
    root = ET.parse(src / 'aloha.xml').getroot()
    root.find('compiler').set('meshdir', (src / 'assets').as_posix())
    for inc in root.findall('include'):
        root.remove(inc)
    root.append(ET.parse(src / 'joint_position_actuators.xml').getroot().find('actuator'))
    root.find('option').attrib.update(timestep=str(DT), integrator='implicitfast',
                                      impratio='12', iterations='35', tolerance='1e-8')
    world = root.find('worldbody')
    ET.SubElement(root.find('asset'), 'material', name='shell', rgba=SHELL)
    for c, k, damp in zip(('waist','shoulder','elbow','forearm_roll','wrist_angle','wrist_rotate'),
                          (900,1400,1050,300,210,75), (10,44,34,10,4,1.3)):
        default = root.find(f".//default[@class='{c}']")
        default.find('position').set('kp', str(k))
        default.find('joint').attrib.update(damping=str(damp), frictionloss='0')
    for b in world.iter('body'):
        b.set('gravcomp', '1')
        if b.get('name','').endswith(('/upper_arm_link','/upper_forearm_link','/wrist_link')):
            for g in b.findall("geom[@class='visual']"):
                g.set('material', 'shell')
    for a, arm in enumerate(ARMS):
        world.find(f".//body[@name='{arm}/base_link']").set('pos', coords([(2*a-1)*BASE,0,0]))
        world.find(f".//site[@name='{arm}/gripper']").set('pos', '.133 0 0')
        for i, side in enumerate(ARMS):
            link = world.find(f".//body[@name='{arm}/{side}_finger_link']")
            for g in link.findall('geom'):
                if g.get('class') != 'visual':
                    link.remove(g)
            pad = box(link, f'{arm}/pad{i}', (.01416,(2*i-1)*.07684,.0229),
                      (.010,.014,.004), DARK, 0)
            pad.attrib.update(friction='1.6 .005 .0002', solref='.005 1', solimp='.96 .99 .001')
    return root, world


def conveyor(world, name, y, width):
    # The collision surface repeats every pitch. Only the belt phase is wrapped.
    body = ET.SubElement(world, 'body', name=name, pos=coords([0,y,0]))
    ET.SubElement(body, 'joint', name=name, type='slide', axis='1 0 0')
    box(body, name+'_surface', (0,0,-.012), (.86,width,.012), '0 0 0 0', 100)
    box(world, name+'_deck', (0,y,-.012), (.81,width,.012), DARK, visual=True)
    for i in range(-8,9):
        box(body, f'{name}_seam{i}', (i*PITCH,0,.0001), (.0007,width,.0001), STEEL, visual=True)
    for s in (-1,1):
        edge = y+s*(width+.009)
        box(world, f'{name}_rail{s}', (0,edge,-.026), (.81,.008,.026), STEEL)
        box(world, f'{name}_trim{s}', (0,edge,.0002), (.81,.002,.0002), GOLD, visual=True)


def tote(world, y):
    b = ET.SubElement(world, 'body', name='bin', pos=coords([0,y,.0001]))
    ET.SubElement(b, 'freejoint', name='bin_free')
    box(b, 'bottom', (0,0,.0025), (.145,.09,.0025), SHELL, .10)
    box(b, 'divider', (0,0,.0325), (.0025,.085,.0275), STEEL, .025)
    for s, arm, tint in zip((-1,1), ARMS, (RGB[1],RGB[0])):
        box(b, arm+'_wall', (s*.1425,0,.0325), (.0025,.085,.0275), SHELL, .025)
        box(b, arm+'_rim', (0,s*.0875,.0325), (.145,.0025,.0275), SHELL, .035)
        box(b, arm+'_socket', (s*.160,0,.038), (.015,.011,.010), STEEL, .008)
        box(b, arm+'_handle', (s*HANDLE_X,0,HANDLE_Z), (.016,.011,.021), GOLD, .015)
        box(b, arm+'_stripe', (s*.071,-.0902,.033), (.058,.0002,.006), tint, visual=True)
        liner = '.55 .69 .84 1' if s < 0 else '.88 .68 .65 1'
        box(b, arm+'_liner', (s*.071,0,.0051), (.068,.084,.0001), liner, visual=True)


def batch(seed):
    rng = np.random.default_rng(seed)
    sizes, angles = parcel_layout(seed)
    colors = rng.permutation([0,1]*3+[int(rng.integers(2))])
    return sizes, angles, colors, rng.uniform(-.025,.025,7)


def parts(world, seed, mode):
    sizes, angles, colors, offsets = batch(seed)
    used = [0,0]
    for i, (size, angle, color, dy) in enumerate(zip(sizes, angles, colors, offsets)):
        x,y,z = size/2
        if mode == 'sorting':
            p = (-.075-i*.098, IN_Y+dy, z+.0001)
        else:
            side = 1-int(color)
            u,v = SLOTS[side,used[side]]
            used[side] += 1
            p = (u, v+(OUT_Y if mode=='dispatch' else 0), FLOOR+z+.0002)
            angle = 0
        b = ET.SubElement(world,'body', name=f'cube{i}', pos=coords(p), euler=coords([0,0,angle]))
        ET.SubElement(b,'freejoint', name=f'part{i}')
        box(b, f'color{i}', (0,0,0), (x,y,z), RGB[color], .04)
        box(b, f'tape{i}', (0,0,z+.00005), (.0028,y,.00005), '.84 .67 .46 1', visual=True)
        box(b, f'label{i}', (.46*x,-.26*y,z+.0001), (.004,.38*y,.0001), '1 1 1 1', visual=True)


def build(seed=0, mode='sorting'):
    if mode not in ('sorting','loaded','dispatch','empty'):
        raise ValueError(mode)
    root, w = robot()
    visual = ET.SubElement(root,'visual')
    ET.SubElement(visual,'global',offwidth='1920',offheight='1200')
    ET.SubElement(visual,'quality',shadowsize='2048',offsamples='4')
    ET.SubElement(w,'light',pos='-.5 -.4 1.7',dir='.3 .2 -1',diffuse='.65 .65 .65')
    ET.SubElement(w,'camera',name='top',pos='0 0 1.52',xyaxes='1 0 0 0 1 0',fovy='35')
    ET.SubElement(w,'camera',name='main',pos='0 -1.48 1.29',xyaxes='1 0 0 0 .61 .79',fovy='35')
    box(w,'bench',(0,0,-.025),(.65,.123,.025),STEEL)
    box(w,'chassis',(0,0,-.075),(.65,.374,.025),DARK)
    for s in (-1,1):
        for t in (-1,1):
            box(w,f'leg{s}_{t}',(s*.59,t*.31,-.41),(.026,.026,.31),STEEL)
    box(w,'ground',(0,0,-.74),(6,6,.02),'.19 .24 .30 1')
    tote(w, OUT_Y if mode=='dispatch' else 0)
    conveyor(w,'infeed',IN_Y,.085)
    conveyor(w,'outfeed',OUT_Y,.105)
    if mode != 'empty':
        parts(w,seed,mode)
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    d = mj.MjData(m)
    for a in range(2):
        q = ik(a,HOME[a])
        d.qpos[8*a:8*a+8] = [*q,.037,.037]
        d.ctrl[7*a:7*a+7] = [*q,.037]
    mj.mj_forward(m,d)
    return m,d


def step(m,d,infeed=0.,outfeed=0.):
    """Prescribe surface speeds in m/s. Loads move solely through friction."""
    for name,speed in (('infeed',infeed),('outfeed',outfeed)):
        joint = d.joint(name)
        joint.qpos[0] = (joint.qpos[0]+PITCH/2)%PITCH-PITCH/2
        joint.qvel[0] = speed
    mj.mj_step(m,d)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=['sorting','loaded','dispatch','empty'], default='sorting')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--speed', type=float, default=.10)
    args = parser.parse_args()
    m,d = build(args.seed,args.mode)
    import mujoco.viewer
    with mujoco.viewer.launch_passive(m,d) as viewer:
        viewer.cam.type = mj.mjtCamera.mjCAMERA_FIXED
        viewer.cam.fixedcamid = m.camera('main').id
        while viewer.is_running():
            start = time.perf_counter()
            for _ in range(5):
                v = args.speed if d.time*abs(args.speed)<.54 else 0.
                step(m,d,v if args.mode=='sorting' else 0.,v if args.mode=='dispatch' else 0.)
            viewer.sync()
            time.sleep(max(0,5*DT-(time.perf_counter()-start)))
