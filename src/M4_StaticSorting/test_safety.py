"""Headless guard checks. Run with python -B -m unittest -v test_safety."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from camera import build, mj, np, ws
from safety import Guard


class TestGuard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model,cls.live = build(7)
        cls.home = cls.live.ctrl.copy()
        cls.cross = np.array([v for a in range(2)
                              for v in [*ws.ik(a,[0,0,.15]),.037]])

    def setUp(self):
        self.guard = Guard(self.model)
        # Deliberately exclude qpos, contacts, site and geometry transforms.
        self.reading = SimpleNamespace(sensordata=self.live.sensordata.copy())
        self.clock = SimpleNamespace(time=.2)

    def test_robot_only_feedback(self):
        g = self.guard
        self.assertEqual(g.robot.nq,16)
        for name in ('bin','infeed','cube0'):
            self.assertEqual(mj.mj_name2id(g.robot,mj.mjtObj.mjOBJ_BODY,name),-1)
        self.reading.sensordata[:22] = np.nan  # Ignore the force channels.
        g.observe(self.reading)
        np.testing.assert_allclose(g.current.qpos,self.live.qpos[:16])
        for arm in ws.ARMS:
            name = arm+'/gripper'
            np.testing.assert_allclose(g.current.site(name).xpos,self.live.site(name).xpos)
        self.assertGreater(g.minimum,.015)
        # Only the encoder packet changes. The live arms remain at home.
        commanded = self.cross.reshape(2,7)
        self.reading.sensordata[g.encoders] = np.c_[commanded,commanded[:,6]].ravel()
        with self.assertRaisesRegex(RuntimeError,'arm gap'):
            g.observe(self.reading)

    def test_crossing_and_braking(self):
        g = self.guard
        path = np.linspace(self.home,self.cross,450)
        g.observe(self.reading)
        before = g.current.qpos.copy()
        margin = g.predict(self.clock,path)
        self.assertLess(margin,.030)
        self.assertGreater(g.distance(g.future),margin)
        np.testing.assert_array_equal(g.current.qpos,before)
        self.assertGreater(g.predict(self.clock,path[:1]),.06)

    def test_scene_checks_sampled_commands_and_age(self):
        g = self.guard
        path = np.linspace(self.home,self.cross,450)[:50]
        g.scene = Mock()
        g.scene.blocked.side_effect = lambda fk,i: i>=15
        self.assertEqual(g.predict(self.clock,path),-1.)
        g.scene.check_time.assert_called_once_with(.2)
        samples = g.scene.blocked.call_args_list
        self.assertEqual(len(samples),g.checks)
        self.assertEqual([c.args[1] for c in samples],[0,15])
        self.assertIs(samples[-1].args[0],g.future)
        np.testing.assert_allclose(g.future.qpos[:6],path[15,:6])
        g.scene.check_time.side_effect = RuntimeError('stale depth')
        with self.assertRaisesRegex(RuntimeError,'stale depth'):
            g.predict(self.clock,path)
        self.assertEqual(g.checks,len(samples))

    def test_audit_is_independent(self):
        g = self.guard
        path = self.home[None,:]
        margin = g.predict(self.clock,path)
        ids = [self.model.geom(name).id for name in ('left/pad0','right/pad0','bench')]
        audit = SimpleNamespace(contact=SimpleNamespace(geom=np.array([
            [ids[0],ids[1]], [ids[0],ids[2]]])))
        g.contacts(audit)
        self.assertEqual(g.episodes,1)
        self.assertIn(('left/pad0','bench'),g.unexpected)
        g.observe(self.reading)
        self.assertEqual(g.predict(self.clock,path),margin)

    def test_invalid_inputs(self):
        self.reading.sensordata[self.guard.encoders[0]] = np.nan
        with self.assertRaisesRegex(RuntimeError,'encoder'):
            self.guard.observe(self.reading)
        with self.assertRaisesRegex(RuntimeError,'invalid joint plan'):
            self.guard.predict(self.clock,np.full((1,14),np.nan))


if __name__=='__main__':
    unittest.main()
