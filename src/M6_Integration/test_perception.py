"""RGB-D regression scenarios. Run with python -B test_perception.py -v."""
import unittest

import numpy as np

from pipeline import Cell, build, dispatch, score, ws
from sorting import Job


def pickup_obstacle(world):
    # Invisible at the first scan. A later change to opacity alone reveals it.
    part = world.find("body[@name='cube1']")
    x, y, _ = np.fromstring(part.get('pos'), sep=' ')
    ws.box(world, 'obstacle', (x, y, .10), (.05, .05, .04),
           '.43 .52 .59 0', visual=True)


class PerceptionTests(unittest.TestCase):
    def cell(self, mode, fixture):
        c = Cell(7, model=build(7, mode, fixture=fixture))
        self.addCleanup(c.cam.close)
        c.idle(.2)
        if mode == 'loaded':
            # Isolate dispatch by simulating seven completed infeed receipts.
            c.expected = dict(enumerate(ws.batch(7)[2]))
            c.success = set(c.expected)
        else:
            c.scan(True)
        return c

    def test_displaced_loaded_bin(self):
        center = np.array([.010, -.005])
        yaw = np.deg2rad(3.)
        co, si = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[co, -si], [si, co]])

        def displace(world):
            # Transform the complete loaded fixture before MuJoCo compilation.
            for name in ['bin'] + [f'cube{i}' for i in range(7)]:
                body = world.find(f"body[@name='{name}']")
                p = np.fromstring(body.get('pos'), sep=' ')
                p[:2] = center + rotation @ p[:2]
                body.set('pos', ws.coords(p))
                body.set('euler', ws.coords([0., 0., yaw]))

        c = self.cell('loaded', displace)
        self.assertTrue(dispatch(c), c.events[-3:])
        self.assertEqual(score(c), 7)
        self.assertEqual(c.guard.episodes, 0)
        self.assertFalse(c.guard.unexpected)
        frames = c.transfer['vision']
        self.assertIsInstance(frames, list)
        self.assertGreaterEqual(len(frames), 3)
        self.assertGreaterEqual(len(c.transfer['rim_checks']), 3)
        for frame in frames:
            self.assertTrue({'time', 'center', 'yaw', 'grips'} <= frame.keys())
            self.assertEqual(np.shape(frame['grips']), (2, 3))
        self.assertTrue(np.all(np.diff([f['time'] for f in frames]) > 0))
        self.assertLess(np.linalg.norm(frames[-1]['center'] - center), .0015)
        self.assertLess(abs(frames[-1]['yaw'] - yaw), np.deg2rad(.5))

    def test_obstructed_bin_corridor(self):
        def barrier(world):
            ws.box(world, 'obstacle', (0., -.16, .05), (.02, .02, .02),
                   ws.STEEL, visual=True)

        c = self.cell('loaded', barrier)
        # Independent audit of the entire attempt, including any transient lift.
        heights = [float(c.d.body('bin').xpos[2])]
        c.hook = lambda m, d, phase: heights.append(float(d.body('bin').xpos[2]))
        with self.assertRaisesRegex(RuntimeError, 'depth obstacle'):
            dispatch(c)
        self.assertEqual(c.phase, 'carry')
        self.assertLess(max(heights) - heights[0], .001)
        self.assertEqual(c.d.joint('outfeed').qpos[0], 0.)

    def test_obstruction_before_planning(self):
        c = self.cell('sorting', pickup_obstacle)
        c.m.geom('obstacle').rgba[3] = 1.
        before, command, start = c.d.qpos.copy(), c.d.ctrl.copy(), c.d.time
        with self.assertRaisesRegex(RuntimeError, 'blocked path'):
            c.plan([Job(0, c.pending[1], 0)])
        self.assertIsNotNone(c.guard.scene.last_hit)
        self.assertEqual(c.d.time, start)
        np.testing.assert_array_equal(c.d.qpos, before)
        np.testing.assert_array_equal(c.d.ctrl, command)

    def test_obstruction_during_approach(self):
        c = self.cell('sorting', pickup_obstacle)
        start = c.d.time

        def reveal(m, d, phase):
            if phase == 'approach' and d.time >= start + .10:
                m.geom('obstacle').rgba[3] = 1.

        c.hook = reveal
        with self.assertRaisesRegex(RuntimeError, 'depth obstacle during motion'):
            c.execute([Job(0, c.pending[1], 0)])
        self.assertGreaterEqual(c.d.time - start, .10)
        self.assertEqual(c.phase, 'approach')
        self.assertGreater(c.guard.scene.frames, 1)
        self.assertIsNotNone(c.guard.scene.last_hit)
        self.assertFalse(c.guard.unexpected)
        self.assertFalse(c.success)


if __name__ == '__main__':
    unittest.main()
