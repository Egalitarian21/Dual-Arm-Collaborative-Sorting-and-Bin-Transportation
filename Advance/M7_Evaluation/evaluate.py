"""Frozen evaluation cases. Each run writes its own batch report and traces."""
import sys
import json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'M6_Integration'))
from pipeline import run
PROTOCOL = json.loads((HERE/'protocol.json').read_text())
OUT = HERE/'results'


def tasks():
    for seed in PROTOCOL['seeds']:
        yield (seed,'dynamic','','predict',False)
    for seed in PROTOCOL['comparison_seeds']:
        for policy in ('predict','exclusive'):
            yield (seed,'indexed','',policy,True)
    for fault in ('lost','miss'):
        yield (PROTOCOL['fault_seed'],'dynamic',fault,'predict',False)


def one(task):
    seed,mode,fault,policy,sort_only = task
    name = f'{mode}_{policy}_{seed}'+('_'+fault if fault else '')
    folder = OUT/name
    result = run(seed,mode,fault,out=folder,policy=policy,sort_only=sort_only)
    print(name,result['ok'],result['error'],result['sorted'],result['seconds'],flush=True)
    return result


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--jobs',type=int,default=2)
    parser.add_argument('--seeds',type=int,nargs='+')
    args = parser.parse_args()
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(one,[t for t in tasks() if not args.seeds or t[0] in args.seeds]))
    if not all(r['ok'] for r in results):
        sys.exit(1)
