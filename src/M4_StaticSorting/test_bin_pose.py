"""RGB-D regression tests. Each fixture changes the scene before compilation."""
import unittest

import numpy as np

from camera import Camera, build, fits, ws


class TestBinPose(unittest.TestCase):
    def observe(self, mode, fixture):
        m,d = build(7,mode,fixture=fixture)
        camera = Camera(m)
        self.addCleanup(camera.close)
        self.assertIsNone(camera.bin_pose())
        for _ in range(100):
            ws.step(m,d)
        # Deliberately incorrect legacy hints must never influence localization.
        parts,slots = camera.read(d,bin_y=.4,bin_x=-.3)
        return camera,parts,slots

    def test_rotated_load(self):
        offset = np.array([.019,-.011])
        angle = np.deg2rad(-6.)
        c,s = np.cos(angle),np.sin(angle)

        def shift(world):
            for body in world.findall('body'):
                if body.get('name')=='bin' or body.get('name','').startswith('cube'):
                    x,y,z = np.fromstring(body.get('pos'),sep=' ')
                    xy = offset + [c*x-s*y,s*x+c*y]
                    body.set('pos',ws.coords([*xy,z]))
                    body.set('euler',ws.coords([0,0,angle]))

        camera,parts,slots = self.observe('loaded',shift)
        pose = camera.bin_pose()
        self.assertIsNotNone(pose)
        self.assertAlmostEqual(pose.time,.2)
        np.testing.assert_allclose(pose.center,offset,atol=.001)
        self.assertAlmostEqual(pose.yaw,angle,delta=np.deg2rad(.25))
        for grip,sign in zip(pose.grips,(-1,1)):
            xy = offset + sign*ws.HANDLE_X*np.array([c,s])
            np.testing.assert_allclose(grip,[*xy,ws.HANDLE_Z],atol=.001)
        np.testing.assert_allclose(pose.to_local(pose.to_world(ws.SLOTS)),ws.SLOTS)
        self.assertFalse(parts)
        self.assertEqual(len(slots),7)
        self.assertTrue(all(fits(p,a,pose.center,pose.yaw) for (a,_),p in slots.items()))

    def test_occluded_handle_keeps_infeed(self):
        def cover(world):
            ws.box(world,'cover',(-.165,0,.103),(.008,.025,.004),ws.STEEL)
        camera,parts,slots = self.observe('sorting',cover)
        self.assertIsNone(camera.bin_pose())
        self.assertIsNone(camera.handles())
        self.assertFalse(slots)
        self.assertEqual(len(parts),7)

    def test_extra_candidate_vetoes_loaded_bin(self):
        def decoy(world):
            ws.box(world,'decoy',(0,-.18,.069),(.016,.011,.021),ws.GOLD)
        camera,_,slots = self.observe('loaded',decoy)
        self.assertIsNone(camera.bin_pose())
        self.assertFalse(slots)

    def test_wrong_separation(self):
        def move_handle(world):
            world.find(".//geom[@name='right_handle']").set('pos','.181 0 .069')
        camera,_,_ = self.observe('empty',move_handle)
        self.assertIsNone(camera.bin_pose())

    def test_rim_rejects_drift_after_handle_occlusion(self):
        camera,_,_ = self.observe('loaded',None)
        pose = camera.bin_pose()
        self.assertTrue(camera.rim_matches(pose))
        pose.center += [.005,0]
        self.assertFalse(camera.rim_matches(pose))

    def test_depth_loss_does_not_reuse_previous_pose(self):
        camera,_,_ = self.observe('empty',None)
        self.assertIsNotNone(camera.bin_pose())
        # With the scene unchanged, inject a sensor fault on the right only.
        camera.depth[:,camera.depth.shape[1]//2:] = np.nan
        self.assertIsNone(camera.bin_pose())


if __name__=='__main__':
    unittest.main()
