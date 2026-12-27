import unittest
import numpy as np
from feedback import Monitor

class Trace:
    def __init__(self):
        self.m = Monitor(); self.t = 0.
        self.bias = np.array([.11, -.05, 8.29748, .02, -.151, .03])
    def run(self, duration, phase, touch=(0, 0), load=0., gap=.032):
        states = []
        for _ in range(round(duration * 500)):
            self.t += .002
            wrench = self.bias.copy(); wrench[2] += load
            states.append(self.m.update(self.t, phase, touch, wrench, gap))
        return states
    def tare(self): self.run(.25, 'tare')
    def contact(self): return self.run(.2, 'close', (.5, .5))[-1]

class FeedbackTests(unittest.TestCase):
    def test_tare_contact_load_and_transport(self):
        t = Trace(); t.tare()
        self.assertTrue(t.m.calibrated)
        np.testing.assert_allclose(t.m.bias, t.bias)
        self.assertEqual(t.contact(), 'contact')
        self.assertEqual(t.run(.22, 'lift', (.5, .5), .392)[-1], 'stable')
        self.assertAlmostEqual(t.m.compensated[2], .392)
        self.assertEqual(t.run(.15, 'transport', (.5, .5), .392)[-1], 'stable')
    def test_empty_one_sided_gap(self):
        t = Trace(); t.tare()
        self.assertEqual(t.run(.3, 'close')[-1], 'empty')
        self.assertEqual(t.run(.3, 'close', (.5, 0))[-1], 'one_sided')
        self.assertEqual(t.run(.2, 'close', (.5, .5), gap=.005)[-1], 'pending')
        self.assertEqual(t.contact(), 'contact')
    def test_early_drop_latched_and_release(self):
        t = Trace(); t.tare(); t.contact()
        self.assertEqual(t.run(.14, 'lift', (0, .5))[-1], 'dropped')
        self.assertEqual(t.run(.2, 'lift', (.5, .5), .392)[-1], 'dropped')
        self.assertEqual(t.run(.25, 'release', gap=.05)[-1], 'released')
        self.assertEqual(t.contact(), 'contact')
    def test_stable_load_loss(self):
        t = Trace(); t.tare(); t.contact()
        t.run(.22, 'lift', (.5, .5), .392)
        self.assertEqual(t.run(.2, 'hold', (.5, .5))[-1], 'dropped')
    def test_transient_and_protocol(self):
        t = Trace()
        self.assertEqual(t.run(.3, 'close', (.5, .5))[-1], 'pending')
        t.tare()
        self.assertEqual(t.run(.3, 'lift', (.5, .5), .392)[-1], 'pending')
        t.contact(); t.run(.2, 'lift', (.5, .5), .392)
        self.assertNotIn('dropped', t.run(.01, 'lift', (0, 0)))
        self.assertEqual(t.run(.2, 'lift', (.5, .5), .392)[-1], 'stable')
    def test_loss_timer_crosses_lift_to_hold(self):
        t = Trace(); t.tare(); t.contact()
        # First let the contact filter decay below threshold.
        t.run(.04, 'lift', (0, .5))
        self.assertEqual(t.run(.04, 'hold', (0, .5))[-1], 'dropped')
    def test_load_and_torque_protection(self):
        t = Trace(); t.tare(); t.contact()
        self.assertEqual(t.run(.22, 'transport', (.5,.5), 1.2)[-1], 'overload')
        t.bias[4] += .15
        self.assertEqual(t.run(.22, 'transport', (.5,.5), .392)[-1], 'overload')

    def test_bad_input_and_touching_tare(self):
        t = Trace(); t.tare()
        old = t.m.filtered_touch.copy()
        self.assertEqual(t.m.update(t.t, 'close', [1, 1], np.zeros(6), .03), 'invalid')
        self.assertEqual(t.m.update(t.t+1, 'close', [1, np.nan], np.zeros(6), .03), 'invalid')
        np.testing.assert_array_equal(old, t.m.filtered_touch)
        self.assertEqual(t.run(.01, 'tare', (1, 0))[-1], 'invalid')
        self.assertFalse(t.m.calibrated)
        t.tare(); self.assertTrue(t.m.calibrated)

if __name__ == '__main__': unittest.main()
