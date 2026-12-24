"""Recompute slot acceptance, scheduling invariants and paired experiment checks."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import mujoco as mj

from run import TESTS, grasp_samples
from scene import ARMS, BINS, CENTER, layout, parcel_layout


def read(path):
    with path.open(encoding='utf-8') as f:
        return list(csv.DictReader(f))


def check_audit(folder, result):
    final = read(folder/'final.csv')
    adaptive = result.get('mode') == 'adaptive'
    if adaptive:
        sizes, _ = parcel_layout(int(result['seed']))
    assert [int(r['cube']) for r in final] == list(range(7))
    occupied = set()
    for r in final:
        side = int(r['color'] == 'blue')
        assert r['color'] == ('red' if int(r['cube']) < 3 else 'blue')
        pos = np.array([float(r['x']), float(r['y'])])
        errors = np.linalg.norm(BINS[side] - pos, axis=1)
        slot = int(np.argmin(errors))
        assert slot == int(r['nearest_slot'])
        height = .036
        inside = True
        if adaptive:
            dims = sizes[int(r['cube'])]
            height = dims[2]
            rotation = np.empty(9)
            quat = np.array([float(r[k]) for k in ('qw','qx','qy','qz')])
            mj.mju_quat2Mat(rotation, quat)
            corners = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])
            points = (corners*dims/2) @ rotation.reshape(3,3).T
            inside = np.all(np.abs(points[:,:2] + pos - BINS[side][slot]) <= [.0495,.047])
        valid = (inside and errors[slot] < .025 and abs(float(r['z'])-height/2) < .003
                 and float(r['speed_m_s']) < .025 and (side, slot) not in occupied)
        assert int(valid) == int(r['valid'])
        if valid:
            occupied.add((side, slot))
    assert len(occupied) == int(result['sorted'])


def check_run(folder, row, draws):
    cfg = TESTS[row['condition']]
    seed = int(row['seed'])
    assert row == {k: str(v) for k, v in json.loads((folder/'result.json').read_text()).items()}
    poses = np.loadtxt(folder/'initial_xy_m.csv', delimiter=',', skiprows=1)
    assert np.array_equal(poses, layout(seed))
    assert np.all(poses[:4, 0] < 0) and np.all(poses[4:, 0] > 0)
    if row.get('mode') in ('vision', 'adaptive') and row['success'] == '1':
        detections = read(folder/'detections.csv')
        assert sorted(int(d['cube']) for d in detections[:7]) == list(range(7))
        assert len(detections) == 8 + int(row['retries'])
        for hit in detections:
            assert hit['color'] == ('red' if int(hit['cube']) < 3 else 'blue')
        for hit in detections[:7]:
            measured = np.array([float(hit['x_m']), float(hit['y_m'])])
            assert np.linalg.norm(measured-poses[int(hit['cube'])]) < .018
        assert detections[-1]['cube'] == '3'
    check_audit(folder, row)
    events = read(folder/'attempts.csv')
    if row.get('mode') == 'adaptive':
        dimensions = ('length_mm', 'width_mm', 'height_mm')
        sizes, angles = parcel_layout(seed)
        parcels = read(folder/'parcels.csv')
        assert len(parcels) == 7
        for i, p in enumerate(parcels):
            assert np.allclose([float(p[k]) for k in dimensions], sizes[i]*1000)
            assert np.isclose(float(p['yaw_deg']), np.rad2deg(angles[i]))
        hits = read(folder/'detections.csv')
        for hit in hits[:7]:
            cube = int(hit['cube'])
            assert np.allclose([float(hit[k]) for k in dimensions], sizes[cube]*1000)
            delta = float(hit['yaw_deg']) - np.rad2deg(angles[cube])
            assert abs((delta+90)%180-90) < 3
        for e in events:
            scans = [h for h in hits if h['cube'] == e['cube'] and float(h['time_s']) <= float(e['end_s'])]
            assert scans and scans[-1]['width_mm'] == e['width_mm']
            assert float(scans[-1]['yaw_deg']) == float(e['grasp_yaw_deg'])
            assert float(e['close_command_mm']) == float(e['width_mm'])/2-4
            assert float(e['grasp_z_mm']) == float(scans[-1]['height_mm'])/2+2
    assert len(events) == int(row['attempts'])
    assert len({e['step'] for e in events}) == int(row['steps'])
    assert sum(int(e['attempt']) > 1 for e in events) == int(row['retries'])
    assert sum(int(e['early_release']) for e in events) == int(row['injections'])
    for e in events:
        step, attempt = int(e['step']), int(e['attempt'])
        samples = grasp_samples(cfg, float(e['width_mm'])) if 'width_mm' in e else cfg.samples
        assert 1 <= attempt <= cfg.cap and int(e['samples']) == samples
        assert e['arm'] == ('left' if step in (1, 2, 3, 7) else 'right')
        target = CENTER if step == 7 else BINS[0][step-1] if step <= 3 else BINS[1][3 if step == 8 else step-4]
        assert np.allclose([float(e['target_x']), float(e['target_y'])], target)
        key = (seed, step, attempt, cfg.slip)
        if e['result'] != 'unreachable':
            assert draws.setdefault(key, e['early_release']) == e['early_release']
        if e['result'] == 'drop':
            assert float(e['pre_release_z_mm']) > 45
    for step in {e['step'] for e in events}:
        group = [e for e in events if e['step'] == step]
        assert len({e['cube'] for e in group}) == 1
        assert [int(e['attempt']) for e in group] == list(range(1, len(group)+1))
        assert all(e['result'] != 'placed' for e in group[:-1])
    assert int(row['success']) == (row['reason'] == 'complete')
    trace = read(folder/'trace.csv')
    if 'lane_wait_s' in row:
        waits = sum(t[a+'_phase'] == 'wait for lane' for a in ARMS for t in trace)
        assert abs(.02*waits-float(row['lane_wait_s'])) < .001
    times = np.array([float(t['time_s']) for t in trace])
    assert np.all(np.diff(times) > 0) and np.all(np.diff(times) <= .02001)
    assert times[-1] == float(row['duration_s'])
    for arm in ARMS:
        tcp = np.array([[float(t[arm+'_'+k]) for k in 'xyz'] for t in trace])
        cmd = np.array([[float(t[arm+'_cmd_'+k]) for k in 'xyz'] for t in trace])
        errors = np.linalg.norm(tcp-cmd, axis=1)*1000
        assert np.allclose(errors, [float(t[arm+'_tracking_mm']) for t in trace], atol=.0003)
    peak = max(float(t[a+'_tracking_mm']) for t in trace for a in ARMS)
    assert abs(peak-float(row['max_tracking_mm'])) <= .0051
    if int(row['success']):
        accepted = [e for e in events if e['result'] == 'placed']
        assert [int(e['step']) for e in accepted] == list(range(1, 9))
        assert len(set(e['cube'] for e in accepted)) == 7
        assert accepted[-2]['cube'] == accepted[-1]['cube'] == '3'
        assert all(float(e['final_xy_error_mm']) <= 25 for e in accepted)
        assert row['sorted'] == '7' and row['shared_overlap'] == row['arm_contact_ticks'] == '0'
        assert float(row['handoff_gap_s']) > 0
        assert float(accepted[-2]['end_s']) < float(accepted[-1]['start_s'])
        assert all(float(t['left_x']) < -.1 for t in trace if t['right_step'] == '8')
        assert not any(float(t['left_x']) > -.1 and float(t['right_x']) < .1 for t in trace)
        assert (events[0]['start_s'] == next(e['start_s'] for e in events if e['step'] == '4')) == cfg.parallel


def verify(root):
    records = read(root/'summary.csv')
    start = min(int(r['seed']) for r in records)
    assert len(records) == 10*len(TESTS)
    keys = {(r['condition'], int(r['seed'])) for r in records}
    assert keys == {(c, s) for c in TESTS for s in range(start, start+10)}
    draws = {}
    for r in records:
        folder = root/r['condition']/r['seed']
        try:
            check_run(folder, r, draws)
        except AssertionError as exc:
            raise AssertionError(f'Inconsistent record in {folder}') from exc
    print('Verified', len(records), 'runs with matched layouts, release draws, slot audits and traces.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=Path('evaluation'))
    verify(parser.parse_args().out)
