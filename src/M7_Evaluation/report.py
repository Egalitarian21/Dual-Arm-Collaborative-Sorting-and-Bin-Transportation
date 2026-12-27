"""Recompute metrics from per-attempt records. Keep adverse cases separate."""
import csv
import json
from statistics import mean
from evaluate import OUT,HERE,PROTOCOL,tasks
from comparison import save
from curves import render


def read_json(path):
    return json.loads(path.read_text(encoding='utf8'))


def main():
    runs = []
    for seed,mode,fault,policy,_ in tasks():
        folder = OUT/(f'{mode}_{policy}_{seed}'+('_'+fault if fault else ''))
        row = read_json(folder/'batch.json')
        assert [row[k] for k in ('seed','mode','fault','policy')]==[seed,mode,fault,policy]
        assert (folder/'forces.csv').stat().st_size>100
        runs.append(row)
    nominal = [r for r in runs if r['mode']=='dynamic' and not r['fault']]
    faults = [r for r in runs if r['fault']]
    indexed = [r for r in runs if r['mode']=='indexed']
    first = hits = drops = 0
    for r in nominal:
        seen = set()
        for g in r['grasps']:
            if g['uid'] not in seen:
                first += g['lifted']
            seen.add(g['uid'])
            hits += g['lifted']
            drops += g['dropped']
    batches = len(nominal)
    n = batches*7
    transfers = [r['carry'] for r in nominal if r['carry']]
    correct = sum(r['sorted'] for r in nominal)
    arrivals = sum(r['carry'] is not None and r['carry']['scored_success'] and r['final']==7
                   for r in nominal)
    total = sum(r['ok'] for r in nominal)
    attempted = sum(len({g['uid'] for g in r['grasps']}) for r in nominal)
    metrics = dict(accuracy=correct/n,first=first/max(1,attempted),collisions=sum(r['collisions'] for r in nominal),
                   drop=drops/max(1,hits),carry=arrivals/max(1,len(transfers)),
                   tilt=max((x['tilt_deg'] for x in transfers),default=180),end_to_end=total/batches)
    t = PROTOCOL['initial_targets']
    passed = {key:(v<=t[key] if key in ('collisions','drop','tilt') else v>=t[key])
              for key,v in metrics.items()}
    summary = dict(metrics=metrics,passed=passed,correct=correct,parts=n,attempted=attempted,first=first,hits=hits,drops=drops,
                   arrivals=arrivals,transfers=len(transfers),total=total,batches=batches,
                   mean_seconds=mean(r['seconds'] for r in nominal),
                   min_gap_mm=min(r['gap_mm'] for r in nominal),
                   parallel_batches=sum(r['parallel_s']>0 for r in nominal),
                   mean_parallel_s=mean(r['parallel_s'] for r in nominal))
    for name in ('E1','E2'):
        with (OUT/(name+'.csv')).open() as f:
            data = list(csv.DictReader(f))
        if name=='E1':
            assert sorted((int(r['seed']),int(r['arms'])) for r in data)==sorted(
                (seed,a) for seed in PROTOCOL['comparison_seeds'] for a in (1,2))
            assert len(data)==6 and all(int(r['correct'])==2 and int(r['collisions'])==0 for r in data)
            summary[name] = {a:mean(float(r['seconds']) for r in data if r['arms']==a) for a in ('1','2')}
        else:
            assert len(data)==32
            summary[name] = {algo:{field:sum(int(r[field]) for r in data if r['detector']==algo)
                                  for field in ('actual','accepted','wrong','retry_requested','physical_drop','early_loss_alarm','lift_permitted')}
                             for algo in ('height','force')}
    for filename in ('E2_attempts','E2_miss'):
        with (OUT/(filename+'.csv')).open() as f:
            rows = list(csv.DictReader(f))
        summary[filename] = {}
        keys = []
        for algo in ('height','force'):
            group = [r for r in rows if r['detector']==algo]
            initial = [r for r in group if r['attempt']=='1']
            retry = [r for r in group if r['attempt']=='2']
            keys.append(sorted((r['case'],r['size'],r['arm']) for r in initial))
            assert len(set(keys[-1]))==len(initial)==(16 if filename=='E2_attempts' else 6)
            if filename=='E2_attempts':
                assert initial==[r for r in data if r['detector']==algo]
            assert len(group)==len(initial)+len(retry)
            assert all(r['wrong']=='0' for r in group)
            summary[filename][algo] = dict(first_trials=len(initial),executed_retries=len(retry),
                recovered=sum(int(r['actual']) for r in retry),
                no_redetection=sum(r['redetected']=='0' for r in initial))
        assert keys[0]==keys[1]
    save('E3.csv',[{k:r[k] for k in ('seed','policy','ok','sorted','sort_s','wait_s','parallel_s','collisions','gap_mm','stops','downtime_s')} for r in indexed])
    summary['E3'] = {policy:mean(r['sort_s'] for r in indexed if r['policy']==policy)
                     for policy in ('predict','exclusive')}
    e4 = read_json(HERE.parents[1]/'results'/'M3_CooperativeTransportation/summary.json')
    assert len(e4)==8 and not any(r['arm_collision_episodes'] for r in e4)
    assert {r['mode'] for r in e4 if r['scene']=='loaded' and not r['fault']}=={'single','feedback','noforce'}
    assert all(r['scored_success'] for r in e4 if r['mode']=='feedback' and not r['fault'])
    render()
    save('E4.csv',[{k:r[k] for k in ('scene','mode','fault','reason','scored_success','tilt_deg','peak_loads','parts_total','parts_inside','changed_side','arm_collision_episodes')} for r in e4])
    save('batches.csv',[{k:r[k] for k in ('seed','fault','ok','error','sorted','final','seconds','sort_s','parallel_s','stops','misses','lost','retries','collisions','gap_mm')} for r in nominal+faults])
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    assert all(passed.values()) and all(r['ok'] and not r['collisions'] for r in runs)
    assert all(r['misses']==int(r['fault']=='miss') and r['lost']==int(r['fault']=='lost') for r in faults)
    assert all(len(r['grasps'])==7 and all(g['lifted'] and not g['dropped'] for g in r['grasps']) for r in indexed)
    assert all(r['stops']==1 and all(e['speed']>0 for e in r['events'] if e['event']=='intercept') for r in nominal)
    veto = read_json(HERE.parents[1]/'results'/'M6_Integration/veto.json')
    assert {r['fault'] for r in veto if r['blocked']}=={'wrong','missing'}
    stress = read_json(HERE.parents[1]/'results'/'M4_StaticSorting/stress.json')
    assert {r['event'] for r in stress} >= {'contention','crossing denied','blocked path'}


if __name__=='__main__':
    main()
