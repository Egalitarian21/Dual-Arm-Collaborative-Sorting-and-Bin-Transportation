"""Contact-driven transport and static seating tests. Run with python check_m1.py."""
import numpy as np
import workstation as ws
from reach_check import check as check_pose


def loaded_clearance(seed):
    """Check vertical finger withdrawal with neighbouring parts in place."""
    m,d = ws.build(seed, 'loaded')
    sizes, _, colors, _ = ws.batch(seed)
    for i, (size, color) in enumerate(zip(sizes, colors)):
        a = 1-int(color)
        pos = d.body(f'cube{i}').xpos.copy()
        for dz in np.linspace(0., .08, 9):
            poses = [(p,0.,.037) for p in ws.HOME]
            poses[a] = (pos+[0,0,dz], 0., size[1]/2+.0098)
            errors = check_pose(m,d,poses)
            assert not errors, (seed,i,dz,errors)


def check(mode, seed):
    m, d = ws.build(seed, mode)
    names = ['bin']+[f'cube{i}' for i in range(7)]
    ids = [m.body(n).id for n in names]
    initial = d.xpos[ids].copy()
    moving = mode != 'loaded'
    depth = tilt = bounce = 0.
    for i in range(1500):
        speed = .12 if 100 <= i < 1350 else 0.
        ws.step(m,d,speed if mode=='sorting' else 0.,speed if mode=='dispatch' else 0.)
        depth = max(depth, -d.contact.dist.min(initial=0.))
        tilt = max(tilt, np.degrees(np.arccos(np.clip(d.xmat[ids[0],8],-1,1))))
        bounce = max(bounce, abs(d.xpos[ids,2]-initial[:,2]).max())
        assert np.isfinite(d.qpos).all() and not d.warning.number.any()
    diff = d.xpos[ids]-initial
    if moving:
        diff[1 if mode=='sorting' else 0:,0] -= .30
    err = abs(diff).max()
    print(f'{mode:9} seed={seed} max drift={err*1000:.3f} mm, '
          f'penetration={depth*1000:.3f} mm, vertical={bounce*1000:.3f} mm, tilt={tilt:.3f} deg')
    assert err < .005 and depth < .001 and bounce < .002 and tilt < 1.
    assert abs(d.qvel[m.jnt_dofadr[m.joint("bin_free").id]:]).max() < .01


if __name__ == '__main__':
    for seed in range(100):
        sizes, angles, colors, dy = ws.batch(seed)
        assert sorted(np.bincount(colors)) == [3,4]
        assert all(np.array_equal(x,y) for x,y in zip((sizes,angles,colors,dy),ws.batch(seed)))
        radii = np.linalg.norm(sizes[:,:2], axis=1)/2
        assert (radii+abs(dy)<.085).all() and 2*radii.max()<.098
    for seed in (0,7,42):
        loaded_clearance(seed)
        for mode in ('sorting','loaded','dispatch'):
            check(mode,seed)
