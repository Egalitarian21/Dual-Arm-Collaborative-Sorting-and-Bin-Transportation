"""E1 common-reach trials and E2 paired detector comparison."""
import csv
from evaluate import HERE,OUT,PROTOCOL
from sorting import Cell,Job,ws,build,np,Reader,Monitor,DT
from trial import fixture,localize,ParcelCamera
import sorting
from xml.etree import ElementTree as ET


def common(seed,single):
    # Two reachable, non-overlapping upstream lanes. Same geometry for both arms.
    def populate(w):
        rng = np.random.default_rng(seed)
        for a,s in enumerate((-1,1)):
            size = ws.PARCEL_SIZES[(PROTOCOL['comparison_seeds'].index(seed)+a)%3]
            body = ET.SubElement(w,'body',name=f'unit{a}',pos=ws.coords([s*.043,.192+rng.uniform(-.003,.003),size[2]/2+.0001]))
            ET.SubElement(body,'freejoint')
            ws.box(body,f'color{a}',(0,0,0),size/2,ws.RGB[1-a],.04)
    c = Cell(seed,model=build(mode='empty',fixture=populate))
    try:
        if single:
            # Park the unused arm clear of the common work envelope at reset.
            park = ws.ik(1,[.32,-.19,.18])
            c.d.qpos[8:14] = c.home[7:13] = c.d.ctrl[7:13] = park
        c.idle(.2)
        belt,_ = c.cam.read(c.d)
        assert len(belt)==2
        jobs = []
        for i,p in enumerate(reversed(belt)):
            p.uid = i
            c.pending[i] = p
            jobs.append(Job(0 if single else i,p,0))
        # The long cross-body reach needs extra settling time. Apply the
        # same approach/return speeds to both conditions.
        original = sorting.T,sorting.TOTAL
        try:
            sorting.T = [(k,1.45 if k in ('approach','return') else v) for k,v in original[0]]
            sorting.TOTAL = sum(round(v/DT) for k,v in sorting.T)
            if single:
                for j in jobs:
                    c.execute([j])
            else:
                c.execute(jobs)
        finally:
            sorting.T,sorting.TOTAL = original
        c.idle(.2)
        _,slots = c.cam.read(c.d)
        correct = sum(int(p.color==1-side) for (side,i),p in slots.items())
        return dict(seed=seed,arms=1 if single else 2,correct=correct,
                    seconds=round(c.d.time,3),per_min=round(60*correct/c.d.time,3),
                    overlap_s=round(c.parallel,3),collisions=c.guard.episodes)
    finally:
        c.cam.close()


def attempts(case,size,detector):
    # Matched stations. Re-observe after a miss and retry once in the same state.
    m,d = build(mode='empty',fixture=fixture(case,size))
    readers = [Reader(m,d,arm) for arm in ws.ARMS]
    home = d.ctrl.copy()
    for _ in range(100):
        ws.step(m,d)
    cam = ParcelCamera(m)
    try:
        for attempt in range(1,PROTOCOL['retries']+2):
            det = localize(cam,d)
            rows = list(probe(case,size,detector,attempt,m,d,readers,det))
            if any(r['accepted'] for r in rows) or attempt>PROTOCOL['retries']:
                yield from rows
                break
            start = d.ctrl.copy()
            for k in range(1,501):
                u = k/500
                d.ctrl[:] = start+(home-start)*u*u*(3-2*u)
                d.ctrl[[6,13]] = .037
                ws.step(m,d)
            for _ in range(100):
                ws.step(m,d)
            found = localize(cam,d)
            for a,row in enumerate(rows):
                row['redetected'] = int(found[a] is not None)
                # Offline explanation of rejected camera observations only.
                if case not in ('empty','one_sided'):
                    row['upright_cos'] = round(float(d.body(f'probe{a}').xmat[8]),4)
            yield from rows
            if not all(p is not None for p in found):
                break
    finally:
        cam.renderer.close()


def probe(case,size,detector,attempt,m,d,readers,det):
    mons = [Monitor(),Monitor()]
    xy = [p[1] if p else [s*.20,ws.IN_Y] for p,s in zip(det,(-1,1))]
    yaw = [p[3] if p else 0 for p in det]
    _,width,height = ws.PARCEL_SIZES[size]
    peak = np.zeros(2)
    states = ['pending']*2
    first = [False]*2
    lost = [False]*2
    for phase,duration in [('approach',.9),('tare',.55),('close',.38),('lift',1.0),('hold',.4)]:
        if phase=='lift' and detector=='force' and not all(first):
            break
        initial = d.ctrl.copy()
        steps = round(duration/DT)
        for k in range(1,steps+1):
            u = k/steps
            b = u*u*(3-2*u)
            for a in range(2):
                z = height/2+.002 + (.094*b if phase=='lift' else .094 if phase=='hold' else 0)
                grip = .037 if (phase in ('approach','tare') or
                                 case=='miss' and attempt==1 or
                                 attempt==1 and case=='dropped' and (phase=='hold' or phase=='lift' and u>.86)) else width/2+.004
                target = np.array([*ws.ik(a,[*xy[a],z],yaw[a]),grip])
                sl = slice(a*7,a*7+7)
                d.ctrl[sl] = initial[sl]+(target-initial[sl])*b if phase=='approach' else target
            ws.step(m,d)
            for a in range(2):
                if phase=='approach':
                    continue
                touch,_,_,gap,_,force = readers[a].read()
                states[a] = mons[a].update(d.time,phase,touch,force,gap)
                if phase=='close':
                    first[a] = states[a]=='contact'
                if states[a]=='dropped':
                    lost[a] = True
                if det[a] is not None:
                    peak[a] = max(peak[a],d.body(f'probe{a}').xpos[2])
    for a in range(2):
        z = d.body(f'probe{a}').xpos[2] if det[a] is not None else 0.
        actual = bool(z>height/2+.080)
        baseline = bool(z>=.085 and d.qpos[8*a+6]>=width/2)
        force_mode = detector=='force'
        dec = states[a]=='stable' if force_mode else baseline
        yield dict(case=case,size=size,arm=a,attempt=attempt,detector=detector,
                   actual=int(actual),accepted=int(dec),wrong=int(dec!=actual),
                   retry_requested=int(not dec and attempt==1),
                   physical_drop=int(peak[a]>.085 and not actual),
                   lift_permitted=int(first[a] if force_mode else True),
                   early_loss_alarm=int(lost[a] if force_mode else False),
                   end_s=round(d.time,3),redetected='',upright_cos='')


def save(name,rows):
    OUT.mkdir(exist_ok=True)
    with (OUT/name).open('w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__=='__main__':
    a = [common(seed,single) for seed in PROTOCOL['comparison_seeds'] for single in (True,False)]
    print(a,flush=True)
    save('E1.csv',a)
    b = [r for case in ('empty','one_sided','stable','dropped')
         for size in (range(3) if case in ('stable','dropped') else [1]) for detector in ('height','force')
         for r in attempts(case,size,detector)]
    save('E2_attempts.csv',b)
    b = [r for r in b if r['attempt']==1]
    save('E2.csv',b)
    save('E2_miss.csv',[r for size in range(3) for detector in ('height','force')
                        for r in attempts('miss',size,detector)])
    print('detector errors',sum(r['wrong'] for r in b))
