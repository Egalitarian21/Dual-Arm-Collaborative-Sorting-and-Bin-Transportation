"""Physical acceptance tests. Offline truth and fixture labels only score outcomes."""
import csv
import json
import numpy as np
from trial import run, CASES, HERE
from sensors import build, ws

OUT = HERE.parents[1]/'results'/'M2_ForceFeedback'


def validate(case,size):
    report = run(case,size,OUT)
    trials = report['attempts']
    first = trials[0]
    assert first['result']==[case,case],report
    assert first['lifted']==(case in ('stable','dropped'))
    assert len(trials)==(2 if case=='dropped' else 1)
    if case=='dropped':
        assert min(first['peak_mm'])>15 and max(first['before_lower_mm'])<5, report
    for attempt in trials:
        assert attempt['released']==['released']*2
        if attempt['lifted']:
            assert all(attempt['verified']) and all(attempt['detected'])
    if first['lifted']:
        assert trials[-1]['result']==['stable']*2 and min(trials[-1]['before_lower_mm'])>35
    with (OUT/f'{case}_{size}.csv').open() as file:
        rows = list(csv.DictReader(file))
    stats = {}
    for arm in ws.ARMS:
        data = [r for r in rows if r['arm']==arm and float(r['attempt'])==1]
        assert not any(r['state'] in ('invalid','overload') for r in data)
        assert not any(r['state']=='empty' for r in data if case!='empty')
        assert all(np.isfinite(float(r[k])) for r in data for k in r if k not in ('arm','phase','state'))
        def mean(phase,field):
            return round(float(np.mean([float(r[field]) for r in data if r['phase']==phase][-50:])),6)
        stats[arm] = dict(tare_N=mean('tare','world_fz'),
                          contact_N=[mean('close','smooth0'),mean('close','smooth1')])
        if case=='stable':
            stats[arm]['hold_N'] = mean('hold','filtered_fz')
            assert abs(stats[arm]['hold_N']-.04*9.81)<.03
        if case=='dropped':
            loss = next(float(r['time_s']) for r in data if r['state']=='dropped')
            fault = [float(r['time_s']) for r in data if r['phase']=='lift'][203]
            stats[arm]['delay_ms'] = round((loss-fault)*1000,2)
            assert 0 <= stats[arm]['delay_ms'] < 150
    report['stats'] = stats
    return report


if __name__=='__main__':
    for mode in ('empty','sorting','loaded','dispatch'):
        m,d = build(mode=mode)
        # The 10 original channels (22 scalars) plus 8 encoders per arm.
        assert m.nsensor==26 and m.nsensordata==38
        for i in range(16):
            name = m.joint(i).name
            assert d.sensor('encoder/'+name).data[0] == d.joint(name).qpos[0]
        for _ in range(25):
            ws.step(m,d)
        assert np.isfinite(d.sensordata).all()
    reports = []
    for case in CASES:
        for size in ([1] if case in CASES[:2] else range(3)):
            report = validate(case,size)
            print(case,size,report['stats'],flush=True)
            reports.append(report)
    (OUT/'summary.json').write_text(json.dumps(reports,indent=2)+'\n',encoding='utf8')
