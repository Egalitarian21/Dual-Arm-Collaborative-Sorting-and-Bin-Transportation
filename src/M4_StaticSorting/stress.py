"""M4 negative cases. All unsafe commands remain inside the planning copy."""
import json
from pathlib import Path
from sorting import Cell,Job,ws,np,build


def main():
    c = Cell(7)
    try:
        c.idle(.2)
        c.scan(True)
        p = c.pending[1]
        c.reserve([Job(0,p,0)])
        assert not c.book.claim(2,(0,0))
        try:
            c.reserve([Job(1,p,1)])
        except RuntimeError as e:
            assert 'reserved' in str(e)
        else:
            raise AssertionError('double assignment')
        c.book.release(1,(0,0))
        # Both wrist centers converge over the divider.
        joint = np.array([v for a in range(2) for v in [*ws.ik(a,[0,0,.15]),.037]])
        path = np.linspace(c.home,joint,450)
        before = c.d.qpos.copy()
        c.guard.scene.update(c.cam,c.guard.current)
        margin = c.guard.predict(c.d,path)
        assert margin < .030 and np.array_equal(c.d.qpos,before)
        c.log('crossing denied',predicted_margin=margin)
        # A physically blocked grasp point is rejected before actuators move.
        def obstacle(w):
            ws.box(w,'blocked',(*p.xy,.089),(.035,.035,.025),ws.STEEL)
        blocked = Cell(7,model=build(7,fixture=obstacle))
        try:
            try:
                blocked.plan([Job(0,p,0)])
            except RuntimeError as e:
                assert 'blocked' in str(e)
                assert blocked.guard.scene.last_hit is not None
                c.log('blocked path',action='inhibit actuators',time_advanced=blocked.d.time)
            else:
                raise AssertionError('entered obstruction')
        finally:
            blocked.cam.close()
        assert not c.guard.episodes
        print(c.events)
        Path(__file__).resolve().parents[2]/'results'/'M4_StaticSorting'/'stress.json'.write_text(json.dumps(c.events,indent=2))
    finally:
        c.cam.close()


if __name__=='__main__':
    main()
