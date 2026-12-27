"""M2 MJCF instrumentation. No changes to M1 assets or controller state."""
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

# Resolve M1 beside M2 even when the version directory is renamed.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from M1_WorkStation import workstation as ws


def install(root):
    """Instrument the wrists, contact pads and robot joints."""
    sensors = ET.SubElement(root, 'sensor')
    for arm in ws.ARMS:
        wrist = root.find(f".//body[@name='{arm}/gripper_link']")
        site = arm + '/ft_origin'
        ET.SubElement(wrist, 'site', name=site, size='.001', rgba='0 0 0 0')
        for kind in ('force', 'torque'):
            ET.SubElement(sensors, kind, name=arm+'/'+kind, site=site)
        imu = arm+'/imu'
        ET.SubElement(wrist,'site',name=imu,pos='.05 0 0',size='.001',rgba='0 0 0 0')
        ET.SubElement(sensors,'accelerometer',name=imu,site=imu)
        for i, side in enumerate(ws.ARMS):
            finger = wrist.find(f".//body[@name='{arm}/{side}_finger_link']")
            pad = finger.find(f"geom[@name='{arm}/pad{i}']")
            name = f'{arm}/touch{i}'
            # A small margin keeps contacts on the face inside the sensing volume.
            half = np.fromstring(pad.get('size'), sep=' ') + .0005
            ET.SubElement(finger, 'site', name=name, type='box', pos=pad.get('pos'),
                          size=ws.coords(half), rgba='0 0 0 0')
            ET.SubElement(sensors, 'touch', name=name, site=name)
    # Append encoder channels after the existing M2 signals. Only instrument
    # the two kinematic chains, including both independently measured fingers.
    for arm in ws.ARMS:
        base = root.find(f".//body[@name='{arm}/base_link']")
        for joint in base.iter('joint'):
            name = joint.attrib['name']
            ET.SubElement(sensors, 'jointpos', name='encoder/'+name, joint=name)


def build(seed=0, mode='sorting', fixture=None):
    """Rebuild the M1 cell with sensors, optionally supplying a test fixture."""
    if mode not in ('empty','sorting','loaded','dispatch'):
        raise ValueError(mode)
    root,w = ws.robot()
    install(root)
    visual = ET.SubElement(root,'visual')
    ET.SubElement(visual,'global',offwidth='1920',offheight='1200')
    ET.SubElement(visual,'quality',shadowsize='2048',offsamples='4')
    ET.SubElement(w,'light',pos='-.5 -.4 1.7',dir='.3 .2 -1',diffuse='.65 .65 .65')
    ET.SubElement(w,'camera',name='top',pos='0 0 1.52',xyaxes='1 0 0 0 1 0',fovy='35')
    ET.SubElement(w,'camera',name='main',pos='0 -1.48 1.29',xyaxes='1 0 0 0 .61 .79',fovy='35')
    ET.SubElement(w,'camera',name='close',pos='0 -.56 .65',xyaxes='1 0 0 0 .60 .80',fovy='31')
    ws.box(w,'bench',(0,0,-.025),(.65,.123,.025),ws.STEEL)
    ws.box(w,'chassis',(0,0,-.075),(.65,.374,.025),ws.DARK)
    for s in (-1,1):
        for t in (-1,1):
            ws.box(w,f'leg{s}_{t}',(s*.59,t*.31,-.41),(.026,.026,.31),ws.STEEL)
    ws.box(w,'ground',(0,0,-.74),(6,6,.02),'.19 .24 .30 1')
    ws.tote(w, ws.OUT_Y if mode=='dispatch' else 0)
    ws.conveyor(w,'infeed',ws.IN_Y,.085)
    ws.conveyor(w,'outfeed',ws.OUT_Y,.105)
    if mode != 'empty':
        ws.parts(w,seed,mode)
    if fixture:
        fixture(w)
    m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    d = mj.MjData(m)
    for a in range(2):
        q = ws.ik(a,ws.HOME[a])
        d.qpos[8*a:8*a+8] = [*q,.037,.037]
        d.ctrl[7*a:7*a+7] = [*q,.037]
    mj.mj_forward(m,d)
    return m,d


class Reader:
    """Return finger forces, raw local wrench, world wrench and inner gap."""
    def __init__(self,m,d,arm):
        self.touch = [d.sensor(f'{arm}/touch{i}').data for i in range(2)]
        self.force = d.sensor(arm+'/force').data
        self.torque = d.sensor(arm+'/torque').data
        self.rotation = d.site(arm+'/ft_origin').xmat.reshape(3,3)
        self.imu = d.sensor(arm+'/imu').data
        self.gravity = m.opt.gravity
        self.tool_mass = float(m.body_subtreemass[m.body(arm+'/gripper_link').id])
        self.fingers = [d.sensor(f'encoder/{arm}/{s}_finger').data for s in ws.ARMS]
        # M1 pad inner faces sit 7.8 mm inward of each slider reference.
        self.offset = .0156

    def read(self):
        local = np.r_[self.force,self.torque]
        world = (local.reshape(2,3) @ self.rotation.T).ravel()
        gap = max(0., sum(q[0] for q in self.fingers)-self.offset)
        acceleration = self.rotation @ self.imu + self.gravity
        corrected = world.copy()
        corrected[:3] -= self.tool_mass*acceleration
        return np.array([s[0] for s in self.touch]), local, world, gap, acceleration, corrected
