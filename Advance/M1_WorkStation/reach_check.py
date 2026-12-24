"""Sample M1 workspace reach using IK, forward kinematics, limits and contacts.

This is a static geometric diagnostic, not a motion planner or a physics trial.
Run in air5058-m1: python reach_check.py [--json report.json]
"""
import argparse
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np
import workstation as ws

TOL = 0.002  # position error, m
PENETRATION = 1e-5
STEP = 0.01  # Cartesian sample spacing, m


def name(m, kind, idx):
    return mj.mj_id2name(m, kind, int(idx)) or f'#{idx}'


def body_arm(m, body):
    while body:
        n = name(m, mj.mjtObj.mjOBJ_BODY, body)
        for arm in ws.ARMS:
            if n.startswith(arm + '/'):
                return arm
        body = int(m.body_parentid[body])
    return None


def check(m, d, poses, bin_offset=None, grip=False):
    """Set both arms to candidate poses; return errors and non-permitted contacts."""
    problems = []
    for a, (xyz, yaw, fingers) in enumerate(poses):
        try:
            q = np.asarray(ws.ik(a, xyz, yaw))
        except (ValueError, ZeroDivisionError, FloatingPointError) as exc:
            problems.append(f'{ws.ARMS[a]} IK: {exc}')
            continue
        if not np.all(np.isfinite(q)):
            problems.append(f'{ws.ARMS[a]} IK non-finite')
            continue
        for j, value in enumerate(q):
            jid = int(m.dof_jntid[8*a+j])
            lo, hi = m.jnt_range[jid]
            if m.jnt_limited[jid] and not lo-1e-8 <= value <= hi+1e-8:
                problems.append(f'{ws.ARMS[a]} joint {name(m, mj.mjtObj.mjOBJ_JOINT, jid)}: {value:.4f} outside [{lo:.4f}, {hi:.4f}]')
        d.qpos[8*a:8*a+8] = [*q, fingers, fingers]
    if bin_offset is not None:
        jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, 'bin_free')
        adr = m.jnt_qposadr[jid]
        d.qpos[adr:adr+3] = np.asarray(bin_offset) + [0, 0, .0001]
        d.qpos[adr+3:adr+7] = [1, 0, 0, 0]
    mj.mj_forward(m, d)
    for a, (xyz, _, _) in enumerate(poses):
        sid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, ws.ARMS[a] + '/gripper')
        error = np.linalg.norm(d.site_xpos[sid] - xyz)
        if error > TOL:
            problems.append(f'{ws.ARMS[a]} FK error {error:.4f} m')
    for c in d.contact[:d.ncon]:
        if c.dist >= -PENETRATION:
            continue
        g1, g2 = int(c.geom1), int(c.geom2)
        a1, a2 = body_arm(m, int(m.geom_bodyid[g1])), body_arm(m, int(m.geom_bodyid[g2]))
        if not (a1 or a2):
            continue
        # Collision filtering in the model handles adjacent robot links. Every
        # remaining penetrating robot contact is reported; no blanket exemption.
        n1 = name(m, mj.mjtObj.mjOBJ_GEOM, g1)
        n2 = name(m, mj.mjtObj.mjOBJ_GEOM, g2)
        allowed = any({n1, n2} == {f'{arm}/pad{i}', f'{arm}_handle'}
                      for arm in ws.ARMS for i in range(2))
        if grip and allowed:
            continue
        problems.append(f'contact {n1} / {n2} ({c.dist:.4f} m)')
    return sorted(set(problems))


def line(p, q):
    p, q = np.asarray(p, float), np.asarray(q, float)
    return [p + (q-p)*t for t in np.linspace(0, 1, max(2, math.ceil(np.linalg.norm(q-p)/STEP)+1))]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json', type=Path, help='write complete machine-readable report')
    args = parser.parse_args()
    m, d = ws.build(seed=0, mode='empty')
    home = [(np.array(ws.HOME[a]), 0., .037) for a in range(2)]
    records = []

    def record(group, label, poses, offset=None, grip=False):
        errors = check(m, d, poses, offset, grip)
        records.append({'group': group, 'sample': label, 'ok': not errors, 'errors': errors})

    # Each arm's assigned half of the indexed infeed window; corners and centre
    # for each of three part heights and both principal finger orientations.
    for a, arm in enumerate(ws.ARMS):
        for dx in (-.06, 0., .06):
            for dy in (-.025, 0., .025):
                for size in ws.PARCEL_SIZES:
                    for yaw in (0., math.pi/2):
                        target = np.array([(-.20 if a == 0 else .20)+dx, ws.IN_Y+dy, size[2]/2])
                        above = target + [0, 0, .08]
                        for k, p in enumerate(line(above, target)):
                            poses = list(home); poses[a] = (p, yaw, size[1]/2 + .0098)
                            record('pick_approach', f'{arm} x={target[0]:.3f} y={target[1]:.3f} h={size[2]:.3f} yaw={yaw:.3f} step={k}', poses)
        for i, xy in enumerate(ws.SLOTS[a]):
            for size in ws.PARCEL_SIZES:
                for yaw in (0.,):
                    target = np.array([*xy, ws.FLOOR+size[2]/2])
                    for k, p in enumerate(line(target+[0, 0, .08], target)):
                        poses = list(home); poses[a] = (p, yaw, size[1]/2 + .0098)
                        record('slot_approach', f'{arm} slot={i} h={size[2]:.3f} yaw={yaw:.3f} step={k}', poses)

    # Both hands approach and carry together with a rigidly displaced bin.
    # yaw=0 is the baseline's vertical grasp convention; pad direction is
    # checked separately against the handle's across-Y gripping axis.
    starts = [np.array([(-1 if a == 0 else 1)*ws.HANDLE_X, 0, ws.HANDLE_Z]) for a in range(2)]
    for k, dz in enumerate(np.linspace(.08, 0, 9)):
        record('handle_approach', f'step={k}', [(p+[0, 0, dz], 0., .0208) for p in starts])
    # Lift, translate along Y to outfeed, then lower. Offsets are bin body
    # positions in the model's initial frame (bin origin is at zero).
    offsets = line([0, 0, 0], [0, 0, .08]) + line([0, 0, .08], [0, ws.OUT_Y, .08])[1:] + line([0, ws.OUT_Y, .08], [0, ws.OUT_Y, 0])[1:]
    for k, offset in enumerate(offsets):
        record('paired_carry', f'step={k} bin={offset.round(4).tolist()}', [(p+offset, 0., .0188) for p in starts], offset, grip=True)

    # Both pads must actually meet their own handle at the carry aperture.
    check(m, d, [(p, 0., .0188) for p in starts], [0, 0, 0], grip=True)
    for arm in ws.ARMS:
        handle = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, arm + '_handle')
        for i in range(2):
            pad = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f'{arm}/pad{i}')
            distance = mj.mj_geomDistance(m, d, pad, handle, .1, None)
            ok = abs(distance) <= .001
            records.append({'group': 'handle_pad_contact', 'sample': f'{arm}/pad{i}',
                            'ok': bool(ok), 'errors': [] if ok else [f'pad-to-handle distance {distance:.4f} m']})

    # The pad-to-pad vector is an independent orientation sanity check.
    check(m, d, [(p, 0., .037) for p in starts], [0, 0, 0])
    for arm in ws.ARMS:
        ids = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f'{arm}/pad{i}') for i in range(2)]
        v = d.geom_xpos[ids[1]] - d.geom_xpos[ids[0]]
        ok = abs(v[1]) / np.linalg.norm(v) > .98
        records.append({'group': 'handle_orientation', 'sample': arm, 'ok': bool(ok), 'errors': [] if ok else [f'pad axis {v.tolist()} is not across world Y']})
    groups = {}
    for row in records:
        g = groups.setdefault(row['group'], {'samples': 0, 'failed': 0})
        g['samples'] += 1; g['failed'] += not row['ok']
    failures = [r for r in records if not r['ok']]
    report = {'passed': not failures, 'groups': groups, 'failures': failures,
              'scope': 'Static sampled IK/FK, joint limits and penetrating contacts; no dynamics, clearance margin, loaded parts, grasp stability or continuous path guarantee.'}
    if args.json:
        args.json.write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({'passed': report['passed'], 'groups': groups, 'first_failures': failures[:20], 'scope': report['scope']}, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
