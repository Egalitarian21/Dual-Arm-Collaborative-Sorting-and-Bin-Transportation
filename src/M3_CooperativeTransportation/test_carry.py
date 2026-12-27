"""Physical M3 acceptance and comparison trials (run with python -B test_carry.py)."""
import json
import csv
import sys
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / 'results' / 'M3_CooperativeTransportation'
from xml.etree import ElementTree as ET
import numpy as np
from carry import carry
from sensors import build, ws, Reader
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'M4_StaticSorting'))
from safety import Guard


def uneven(w):
    # Four 40 g parts on one side, settled in real contact, no welds.
    size = ws.PARCEL_SIZES[1]
    for i, (x, y) in enumerate(ws.SLOTS[0]):
        body = ET.SubElement(w, 'body', name=f'uneven{i}', pos=ws.coords([x, y, ws.FLOOR+size[2]/2+.0002]))
        ET.SubElement(body, 'freejoint')
        ws.box(body, f'uneven_geom{i}', (0, 0, 0), size/2, ws.RGB[0], .04)


def run(scene, mode='feedback', fault=None):
    m, d = build(seed=0, mode='loaded' if scene == 'loaded' else 'empty',
                 fixture=uneven if scene == 'uneven' else None)
    count = [0]
    guard = Guard(m)
    socket_test = [False]
    start_time = d.time
    readers = [Reader(m, d, arm) for arm in ws.ARMS]
    trace = []
    def callback(m, d):
        count[0] += 1
        guard.contacts(d, 'carry')
        if not socket_test[0]:
            for g1, g2 in d.contact.geom:
                labels = (guard.labels[g1], guard.labels[g2])
                for arm in ws.ARMS:
                    if f'{arm}_handle' in labels and any(s.startswith(arm+'/pad') for s in labels):
                        # Replay the actual contact geometry with its target label
                        # changed to socket; the guard must reject it.
                        fake = Guard(m)
                        handle_id = m.geom(f'{arm}_handle').id
                        fake.labels[handle_id] = f'{arm}_socket'
                        fake.contacts(d, 'carry')
                        socket_test[0] = any(dst == f'{arm}_socket' for _, dst in fake.unexpected)
        values = [d.time]
        for reader in readers:
            touch, raw, world, gap, accel, corrected = reader.read()
            values.extend([*touch, gap, *raw, *world, *corrected])
        trace.append(values)
    result = carry(m, d, mode, fault, callback)
    result['scene'] = scene
    result['ticks'] = count[0]
    result['unexpected_contacts'] = [list(p) for p in sorted(guard.unexpected)]
    result['arm_collision_episodes'] = guard.episodes
    result['socket_guard_check'] = socket_test[0]
    if scene == 'loaded':
        OUT.mkdir(exist_ok=True)
        filename = f'{mode}_{fault or "nominal"}_trace.csv'
        names = ['time_s']
        for arm in ws.ARMS:
            names += [f'{arm}_{n}' for n in ('touch0', 'touch1', 'gap')]
            for prefix in ('raw', 'world', 'accel_corrected'):
                names += [f'{arm}_{prefix}_{n}' for n in ('fx','fy','fz','tx','ty','tz')]
        for arm in ws.ARMS:
            names += [f'{arm}_tare_compensated_{n}' for n in ('fx','fy','fz','tx','ty','tz')]
        samples = np.asarray(trace)
        tared = samples[(samples[:, 0] >= start_time+2.12) & (samples[:, 0] <= start_time+2.32)]
        if not len(tared):
            raise RuntimeError('tare trace interval missing')
        bias = [tared[:, 16:22].mean(axis=0), tared[:, 37:43].mean(axis=0)]
        trace = [row + list(np.asarray(row[16:22])-bias[0]) +
                 list(np.asarray(row[37:43])-bias[1]) for row in trace]
        with open(OUT / filename, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f); writer.writerow(names); writer.writerows(trace)
        result['trace'] = filename
    names = [f'cube{i}' for i in range(7)] if scene == 'loaded' else ([f'uneven{i}' for i in range(4)] if scene == 'uneven' else [])
    # Offline containment check. The controller never sees body poses.
    origin = d.body('bin').xpos.copy()
    rotation = d.body('bin').xmat.reshape(3, 3).copy()
    relative = [rotation.T @ (d.body(name).xpos-origin) for name in names]
    result['parts_inside'] = int(sum(abs(p[0]) < .14 and abs(p[1]) < .085 and .005 < p[2] < .075 for p in relative))
    result['parts_total'] = len(names)
    result['changed_side'] = sum(int(p[0]*m.body(name).pos[0]<0) for p,name in zip(relative,names))
    if scene=='loaded':
        result['changed_side'] = sum(int(p[0]*(1-2*int(ws.batch(0)[2][i]))<0)
                                     for i,p in enumerate(relative))
    return result


def main():
    cases = [('empty','feedback',None), ('loaded','feedback',None),
             ('uneven','feedback',None), ('loaded','feedback','failed_grip'),
             ('loaded','feedback','drop'), ('loaded','single',None),
             ('loaded','noforce',None), ('loaded','noforce','failed_grip')]
    results = [run(*case) for case in cases]
    OUT.mkdir(exist_ok=True)
    (OUT / 'summary.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
    print(json.dumps(results, indent=2))
    for r in results:
        assert r['ticks'] > 0
    for r in results[:3]:
        assert r['tilt_deg']<=5 and not r['changed_side'], r
        assert r['ok'] and r['scored_success'] and r['parts_inside'] == r['parts_total'], r
        assert not r['unexpected_contacts'] and not r['arm_collision_episodes'] and r['socket_guard_check'], r
    assert results[3]['reason'] == 'grip' and results[3]['max_lift_m'] < .002
    assert results[4]['reason'] == 'transport_fault' and not results[4]['ok']
    assert results[4]['tilt_deg']<=5 and results[4]['parts_inside']==7 and not results[4]['changed_side']
    assert results[6]['scored_success']

if __name__ == '__main__': main()
