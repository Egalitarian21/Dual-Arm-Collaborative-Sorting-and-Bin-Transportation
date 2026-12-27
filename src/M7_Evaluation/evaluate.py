"""Frozen evaluation cases. Each run writes its own batch report and traces."""
import sys
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'M6_Integration'))
from pipeline import run
PROTOCOL = json.loads((HERE.parents[1]/'config'/'protocol.json').read_text())
OUT = HERE.parents[1]/'results'/'M7_Evaluation'


def tasks():
    for seed in PROTOCOL['seeds']:
        yield (seed,'dynamic','','predict',False)
    for seed in PROTOCOL['comparison_seeds']:
        for policy in ('predict','exclusive'):
            yield (seed,'indexed','',policy,True)
    for fault in ('lost','miss'):
        yield (PROTOCOL['fault_seed'],'dynamic',fault,'predict',False)


def one(task,root=OUT,vary_bin=False):
    seed,mode,fault,policy,sort_only = task
    name = f'{mode}_{policy}_{seed}'+('_'+fault if fault else '')
    folder = root/('shifted_'+name if vary_bin else name)
    result = run(seed,mode,fault,out=folder,policy=policy,sort_only=sort_only,vary_bin=vary_bin)
    print(name,result['ok'],result['error'],result['sorted'],result['seconds'],flush=True)
    return result


if __name__=='__main__':
    import argparse
    from functools import partial
    parser = argparse.ArgumentParser()
    parser.add_argument('--jobs',type=int,default=2)
    parser.add_argument('--seeds',type=int,nargs='+')
    parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--vary-bin',action='store_true',help='repeat ten dynamic runs with bin jitter')
    args = parser.parse_args()
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        selected = [t for t in tasks() if not args.seeds or t[0] in args.seeds]
        if args.vary_bin:
            selected = [t for t in selected if t[1]=='dynamic' and not t[2]]
        results = list(pool.map(partial(one,root=args.out,vary_bin=args.vary_bin),selected))
    if not results:
        parser.error('no protocol seeds selected')
    keys = ('seed','mode','policy','fault','vary_bin','ok','error','sorted','final','seconds',
            'collisions','unexpected','gap_mm','depth_frames','depth_checks')
    summary = [{k:r[k] for k in keys} for r in results]
    for row,run_data in zip(summary,results):
        if run_data['carry']:
            for field in ('max_grip_error_mm','fixed_grip_error_mm','tilt_deg','peak_loads','scored_success'):
                row[field] = run_data['carry'][field]
    name = 'shifted_runs.json' if args.vary_bin else 'perception_runs.json'
    (args.out/name).write_text(json.dumps(summary,indent=2)+'\n',encoding='utf8')
    if not all(r['ok'] for r in results):
        sys.exit(1)
