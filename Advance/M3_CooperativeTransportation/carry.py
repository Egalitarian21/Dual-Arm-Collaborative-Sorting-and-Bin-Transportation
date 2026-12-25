"""Physical cooperative bin transport, using M2 wrist and touch sensors.

Inputs: M2 sensors.build model/data at the origin, arms at HOME. Belts remain
stopped. The scene's fixed handle geometry and outfeed pose are known. Ground
truth bin pose is used solely for offline scoring, never control decisions.
"""
import math
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'M2_ForceFeedback'))
from sensors import Reader, ws
from feedback import Monitor, Config

CARRY_HEIGHT = .025
TEST_HEIGHT = .012

def carry(m, d, mode='feedback', fault=None, on_step=None):
    if mode not in ('feedback', 'single', 'noforce'):
        raise ValueError('mode must be feedback, single or noforce')
    if fault not in (None, 'failed_grip', 'drop'):
        raise ValueError('fault must be None, failed_grip or drop')
    readers = [Reader(m, d, a) for a in ws.ARMS]
    # Handles are 22 mm wide; the payload is much heavier than an M2 parcel.
    config = Config(min_aperture=.016, max_aperture=.030, min_load=.08,
                    max_load=5., unloaded_load=.05, torque_limit=1.)
    monitors = [Monitor(config), Monitor(config)]
    phases = []
    states = ['pending', 'pending']
    loads = [0., 0.]
    peak_load = [0., 0.]
    peak_tilt = 0.
    start_bin = d.body('bin').xpos.copy()
    max_height = float(start_bin[2])
    last_touch = [[0., 0.], [0., 0.]]
    active = [True, mode != 'single']
    failed = None
    lost_arms = set()
    fault_states = None
    home = d.ctrl.copy()
    trim = 0.
    max_trim = 0.

    def tick(phase=None):
        nonlocal states, loads, peak_tilt, max_height, last_touch
        ws.step(m, d)
        if on_step is not None:
            on_step(m, d)
        mat = d.body('bin').xmat.reshape(3, 3)
        tilt = math.degrees(math.acos(float(np.clip(mat[2, 2], -1, 1))))
        peak_tilt = max(peak_tilt, tilt)
        max_height = max(max_height, float(d.body('bin').xpos[2]))
        if phase:
            for a in range(2):
                touch, raw, world, gap, accel, corrected = readers[a].read()
                last_touch[a] = touch.tolist()
                states[a] = monitors[a].update(d.time, phase, touch, corrected, gap)
                loads[a] = float(monitors[a].filtered_wrench[2])
                peak_load[a] = max(peak_load[a], loads[a])
        return states[:]

    def target(offset, gripping):
        values = home.copy()
        for a in range(2):
            if not active[a]:
                continue
            p = [(2*a-1)*(ws.HANDLE_X+trim), 0., ws.HANDLE_Z]
            q = ws.ik(a, np.asarray(p) + offset)
            values[7*a:7*a+6] = q
            values[7*a+6] = .015 if gripping else .037
        if fault == 'failed_grip':
            values[13] = .037
        for a in lost_arms:
            values[7*a+6] = .037
        return values

    def dwell(phase, seconds):
        for _ in range(round(seconds / ws.DT)):
            tick(phase)
        phases.append((phase, states[:]))

    def move_controls(dest, seconds, phase=None):
        old = d.ctrl.copy()
        for k in range(1, round(seconds/ws.DT)+1):
            u = k / round(seconds/ws.DT)
            d.ctrl[:] = old + (dest-old)*(u*u*(3-2*u))
            tick(phase)

    def move_offset(start, end, seconds, phase, stop_on_fault):
        nonlocal trim,max_trim
        for k in range(1, round(seconds/ws.DT)+1):
            u = k / round(seconds/ws.DT)
            v = u*u*(3-2*u)
            offset = np.asarray(start)*(1-v) + np.asarray(end)*v
            # Differential horizontal loads indicate squeeze/tension. Preserve
            # the common center and allow asymmetric vertical support.
            if mode=='feedback' and phase=='transport':
                tension = (monitors[1].filtered_wrench[0]-monitors[0].filtered_wrench[0])/2
                target_trim = float(np.clip(-.00012*tension,-.0005,.0005))
                trim += .04*(target_trim-trim)
                max_trim = max(max_trim,abs(trim))
            else:
                trim *= .96
            d.ctrl[:] = target(offset, True)
            if fault == 'drop' and phase == 'transport' and u >= .3:
                d.ctrl[13] = .037
            status = tick(phase)
            if stop_on_fault and any(status[a] in ('dropped', 'overload', 'invalid') for a in range(2) if active[a]):
                lost_arms.update(a for a in range(2) if status[a] == 'dropped')
                return offset, status
        return np.asarray(end), states[:]

    # Settle at home, approach with open jaws, tare at contact height.
    for _ in range(150): tick()
    move_controls(target([0, 0, .08], False), 1.0)
    move_controls(target([0, 0, 0], False), .8)
    dwell('tare', .30)
    if mode == 'feedback' and not all(mon.calibrated for mon in monitors):
        failed = 'tare'
    if failed is None:
        d.ctrl[:] = target([0, 0, 0], True)
        dwell('close', .65)
        if mode == 'feedback' and any(states[a] != 'contact' for a in range(2) if active[a]):
            failed = 'grip'
    offset = np.zeros(3)
    if failed is None:
        offset, status = move_offset(offset, [0, 0, TEST_HEIGHT], .8, 'lift', mode == 'feedback')
        if mode == 'feedback' and any(s in ('dropped', 'overload', 'invalid') for s in status):
            failed = 'lift_fault'
            fault_states = status[:]
        else:
            dwell('hold', .4)
            if mode == 'feedback' and any(states[a] != 'stable' for a in range(2)):
                failed = 'load'
                fault_states = states[:]
    if failed is None:
        offset, status = move_offset(offset, [0, 0, CARRY_HEIGHT], .8, 'lift', mode == 'feedback')
        if mode == 'feedback' and any(s in ('dropped', 'overload', 'invalid') for s in status):
            failed = 'lift_fault'
            fault_states = status[:]
    if failed is None:
        offset, status = move_offset(offset, [0, ws.OUT_Y, CARRY_HEIGHT], 3., 'transport', mode == 'feedback')
        if mode == 'feedback' and any(s in ('dropped', 'overload', 'invalid') for s in status):
            failed = 'transport_fault'
            fault_states = status[:]
    if failed is None:
        offset, _ = move_offset(offset, [0, ws.OUT_Y, .003], 1.5, 'lower', False)
    else:
        # Lower together onto the support below this short, preverified path.
        # A lost gripper stays open. Avoid dragging a one-sided load sideways.
        if offset[2] > 1e-6:
            offset, _ = move_offset(offset, [0, offset[1], .003], 1.5, 'lower', False)
    # Confirm that support has taken the load before opening either gripper.
    dwell('lower', .35)
    support = all(loads[a] <= .15 for a in range(2) if active[a])
    while mode == 'feedback' and not support and offset[2] > -.002:
        next_z = max(-.002, offset[2] - .00025)
        offset, _ = move_offset(offset, [0, offset[1], next_z], .08, 'lower', False)
        for _ in range(round(.04 / ws.DT)):
            tick('lower')
        support = all(loads[a] <= .15 for a in range(2) if active[a])
    if mode == 'feedback' and not support:
        failed = failed or 'support_unconfirmed'
        released = False
    else:
        d.ctrl[:] = target(offset, False)
        dwell('release', .5)
        released = all(states[a] == 'released' for a in range(2) if active[a])
    if released or mode != 'feedback':
        move_controls(target(np.asarray(offset)+[0, 0, .08], False), .8)
        move_controls(home, 1.)
        for _ in range(100): tick()
    # Ground truth is for scoring only, after all controller decisions.
    bin_pos = d.body('bin').xpos.copy()
    arrived = bool(abs(bin_pos[1]-ws.OUT_Y) < .035 and abs(bin_pos[0]) < .04 and abs(bin_pos[2]-.0001) < .025)
    return dict(ok=bool(failed is None and released), reason=failed,
                mode=mode, fault=fault, tilt_deg=float(peak_tilt), loads=loads,
                peak_loads=peak_load, max_trim_mm=max_trim*1000, phase_states=phases, final_states=states,
                fault_states=fault_states,
                touches=last_touch, bin_final=bin_pos.tolist(),
                max_lift_m=float(max_height-start_bin[2]), released=released,
                support_confirmed=support, arrived=arrived,
                scored_success=bool(failed is None and released and arrived))
