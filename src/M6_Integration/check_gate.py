"""Inject invalid preloads only at model initialization, then exercise dispatch."""
import json
from pipeline import HERE,Cell,ws,build,dispatch


def run(fault):
    def change(w):
        cubes = [w.find(f"body[@name='cube{i}']") for i in range(7)]
        if fault=='missing':
            w.remove(cubes[0])
        if fault=='wrong':
            g = cubes[0].find('geom')
            g.set('rgba',ws.RGB[1-ws.RGB.index(g.get('rgba'))])
    c = Cell(7,model=build(7,'loaded',fixture=change))
    try:
        # Simulate seven positive upstream receipts to isolate the visual veto.
        c.expected = dict(enumerate(ws.batch(7)[2]))
        c.success = set(c.expected)
        c.idle(.2)
        ok = dispatch(c)
        assert not ok and c.phase=='inspect' and c.d.joint('outfeed').qpos[0]==0
        return dict(fault=fault,blocked=not ok,events=c.events)
    finally:
        c.cam.close()


if __name__=='__main__':
    records = [run(f) for f in ('missing','wrong')]
    path = HERE.parents[1]/'results'/'M6_Integration'/'veto.json'
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(records,indent=2))
    print(records)
