"""Physical cooperative bin transport, using M2 wrist and touch sensors.

Inputs: M2 sensors.build model/data, arms at HOME and stationary belts.
Grasp references come from RGB-D. The outfeed and bar dimensions are calibrated.
"""
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'M2_ForceFeedback'))
sys.path.insert(0, str(HERE.parent / 'M4_StaticSorting'))
from sensors import Reader, ws
from feedback import Monitor, Config
from carry_audit import BinAudit
from camera import BinPose, Camera
from safety import Guard
from depth_guard import DepthGuard, DepthObstacle

CARRY_HEIGHT = .025
TEST_HEIGHT = .012

def carry(m, d, mode='feedback', fault=None, on_step=None, *, camera=None, guard=None):
    """Share the cell's imager and joint guard, or own them in M3-only trials."""
    guard = guard or Guard(m)
    if guard.scene is None:
        guard.scene = DepthGuard(guard.robot)
    cam = camera or Camera(m)
    audit = BinAudit(d)

    def record(m, d):
        audit.sample(d)
        if on_step is not None:
            on_step(m, d)

    try:
        result = _carry(m, d, mode, fault, record, cam, guard)
        return audit.score(d, result)
    finally:
        if camera is None:
            cam.close()


def _carry(m, d, mode, fault, on_step, cam, guard):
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
    last_touch = [[0., 0.], [0., 0.]]
    active = [True, mode != 'single']
    failed = None
    lost_arms = set()
    fault_states = None
    home = d.ctrl.copy()
    trim = 0.
    max_trim = 0.
    vision = []
    rim_checks = []
    pose = None
    payload = None
    scene = guard.scene

    def measure():
        nonlocal pose, payload
        if cam.time != d.time:
            cam.frame(d)
        seen = cam.bin_pose()
        if (seen is None or seen.time != d.time or np.linalg.norm(seen.center) > .020
                or abs(seen.yaw) > np.deg2rad(5)
                or np.max(abs(seen.grips[:,2]-ws.HANDLE_Z)) > .004):
            raise RuntimeError('missing or unsafe RGB-D grasp')
        if pose is not None and np.max(abs(seen.grips-pose.grips)) > .004:
            raise RuntimeError('unstable RGB-D grasp')
        pose = payload = seen
        vision.append(dict(time=pose.time,center=pose.center.tolist(),yaw=pose.yaw,
                           grips=pose.grips.tolist()))
        scene.update(cam,guard.current,bin_pose=pose)
        scene.require_corridor(pose)

    def tick(phase=None):
        nonlocal states, loads, last_touch, payload
        ws.step(m, d)
        guard.observe(d,'carry')
        if on_step is not None:
            on_step(m, d)
        # During occlusion the commanded load follows both measured tool tips.
        # Refresh the remaining swept volume, including the landing patch.
        if pose is not None and d.time-scene.time >= scene.PERIOD-1e-8:
            cam.frame(d)
            if not phases and d.time-pose.time > .25:
                if not cam.rim_matches(pose):
                    raise DepthObstacle('lost visual alignment before closure')
                rim_checks.append(float(d.time))
            if phase in ('lift','hold','transport','lower') and all(active):
                tips = guard.current.site_xpos[scene.tips]
                dx,dy = tips[1,:2]-tips[0,:2]
                payload = BinPose(tips[:,:2].mean(axis=0),float(np.arctan2(dy,dx)),tips,d.time)
            lift = max(0.,float(payload.grips[:,2].max()-ws.HANDLE_Z))
            scene.update(cam,guard.current,bin_pose=payload,lift=lift)
            if phase != 'release' and (phase is not None or not phases):
                scene.require_corridor(payload)
            if scene.blocked(guard.current,0):
                raise DepthObstacle(f'depth obstacle at gripper: {scene.last_hit}')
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
        # Both arms share the same rigid translation and rotation. Recenter
        # the measured grasp on the outfeed without changing the bar spacing.
        progress = np.clip(offset[1]/(ws.OUT_Y-pose.center[1]),0.,1.)
        yaw = pose.yaw*(1-progress)
        axis = np.array([np.cos(yaw),np.sin(yaw)])
        for a in range(2):
            if not active[a]:
                continue
            reach = np.linalg.norm(pose.grips[a,:2]-pose.center)+trim
            xy = pose.center+(2*a-1)*reach*axis
            q = ws.ik(a, np.array([*xy,pose.grips[a,2]])+offset, yaw)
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

    def move_controls(dest, seconds, phase=None, reacquire=False):
        old = d.ctrl.copy()
        steps = round(seconds/ws.DT)
        for k in range(steps):
            # Re-fit while both tops are visible. A missing pair aborts before
            # descent. Only the final, occluded approach uses the locked pose.
            if reacquire and k in (steps//5,2*steps//5):
                measure()
                dest = target([0,0,.08],False)
            if k == 0 or k % round(scene.PERIOD/ws.DT) == 0:
                u = np.arange(k+1,steps+1)[:,None]/steps
                plan = old + (dest-old)*(u*u*(3-2*u))
                if guard.predict(d,plan) < .03:
                    raise RuntimeError(f'blocked carry approach: {scene.last_hit}')
            u = (k+1)/steps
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
    measure()
    try:
        move_controls(target([0, 0, .08], False), 1.0, reacquire=True)
        destination = np.array([0., ws.OUT_Y])-pose.center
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
            offset, status = move_offset(offset, [*destination, CARRY_HEIGHT], 3., 'transport', mode == 'feedback')
            if mode == 'feedback' and any(s in ('dropped', 'overload', 'invalid') for s in status):
                failed = 'transport_fault'
                fault_states = status[:]
        if failed is None:
            offset, _ = move_offset(offset, [*destination, .003], 1.5, 'lower', False)
        else:
            # Lower together onto the support below this short, preverified path.
            # A lost gripper stays open. Avoid dragging a one-sided load sideways.
            if offset[2] > 1e-6:
                offset, _ = move_offset(offset, [*offset[:2], .003], 1.5, 'lower', False)
        # Confirm that support has taken the load before opening either gripper.
        dwell('lower', .35)
        support = all(loads[a] <= .15 for a in range(2) if active[a])
        while mode == 'feedback' and not support and offset[2] > -.002:
            next_z = max(-.002, offset[2] - .00025)
            offset, _ = move_offset(offset, [*offset[:2], next_z], .08, 'lower', False)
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
    except DepthObstacle as exc:
        # End this simulation with both commands held. Do not blindly descend
        # onto an obstacle or report a successful release.
        failed, support, released = str(exc), False, False
    return dict(ok=bool(failed is None and released), reason=failed,
                mode=mode, fault=fault, vision=vision, rim_checks=rim_checks, loads=loads,
                peak_loads=peak_load, max_trim_mm=max_trim*1000, phase_states=phases, final_states=states,
                fault_states=fault_states,
                touches=last_touch,
                released=released, support_confirmed=support)
