"""Online, sensor-only grasp monitor. All times are simulation seconds.

Call at each sensor sample. Wrench must already be rotated into world axes and
in a fixed tool orientation; positive z is supported load. Unloaded tare can
remove static tool gravity at that orientation. Tare while stationary and
unloaded; repeat it after a significant orientation change unless tool gravity
is compensated independently. Defaults are initial values, not validated limits.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Config:
    filter_tau: float = 0.02
    tare_window: float = 0.20
    contact_window: float = 0.08
    close_window: float = 0.20
    stable_window: float = 0.10
    loss_window: float = 0.04
    release_window: float = 0.10
    touch_on: float = 0.10
    min_aperture: float = 0.020
    max_aperture: float = 0.045
    min_load: float = 0.15
    max_load: float = 0.80
    unloaded_load: float = 0.10
    torque_limit: float = .08
    anomaly_window: float = .04


class Monitor:
    """One monitor per gripper. A tare starts a new attempt and clears latches.

    `pending` means no decision yet, never permission to lift. `contact` is
    permission to start a test lift, not proof of a successful grasp. `stable`
    requires a sustained load in lift/hold/transport. `dropped` is latched
    until release, a new close after release, or a new tare. `released` only
    confirms unloaded sensors, not placement (which requires vision).
    Malformed or nonmonotonic samples return `invalid` without changing state.
    Contact during tare returns `invalid` and restarts calibration.
    """
    _phases = {'tare', 'close', 'lift', 'hold', 'transport', 'lower', 'release'}

    def __init__(self, config=None):
        self.config = config or Config()
        self.filtered_touch = np.zeros(2)
        self.compensated = np.zeros(6)
        self.filtered_wrench = np.zeros(6)
        self.bias = np.zeros(6)
        self.calibrated = False
        self._last_t = None
        self._phase = None
        self._since = {}
        self._tare_samples = []
        self._contact_latched = False
        self._stable_latched = False
        self._dropped = False
        self._released = False
        self._filter_initialized = False

    def _elapsed(self, name, condition, t, duration):
        if not condition:
            self._since.pop(name, None)
            return False
        start = self._since.setdefault(name, t)
        return t - start + 1e-12 >= duration

    def update(self, t, phase, touch, wrench, aperture):
        try:
            t = float(t)
            aperture = float(aperture)
            touch = np.asarray(touch, dtype=float)
            wrench = np.asarray(wrench, dtype=float)
            valid = (phase in self._phases and math.isfinite(t) and
                     math.isfinite(aperture) and aperture >= 0 and
                     touch.shape == (2,) and wrench.shape == (6,) and
                     np.isfinite(touch).all() and np.isfinite(wrench).all() and
                     (self._last_t is None or t > self._last_t))
        except (ValueError, TypeError):
            return 'invalid'
        if not valid:
            return 'invalid'

        previous_t = self._last_t
        self._last_t = t
        if phase != self._phase:
            carry_loss = (self._since.get('loss') if self._phase in
                          {'lift', 'hold', 'transport'} and phase in
                          {'lift', 'hold', 'transport'} else None)
            self._since.clear()
            if carry_loss is not None:
                self._since['loss'] = carry_loss
            if phase == 'tare':
                self._tare_samples = []
                self.calibrated = False
                self._contact_latched = self._stable_latched = False
                self._dropped = self._released = False
            elif phase == 'close' and self._released:
                self._contact_latched = self._stable_latched = False
                self._dropped = self._released = False
            self._phase = phase

        c = self.config
        if phase == 'tare':
            if np.any(touch >= c.touch_on):
                self._tare_samples = []
                self._since.pop('tare', None)
                self.calibrated = False
                return 'invalid'
            self._tare_samples.append(wrench.copy())
            self.bias = np.mean(self._tare_samples, axis=0)
            self.calibrated = self._elapsed('tare', True, t, c.tare_window)
        self.compensated = wrench - self.bias
        if not self._filter_initialized:
            self.filtered_touch = touch.copy()
            self.filtered_wrench = self.compensated.copy()
            self._filter_initialized = True
        else:
            dt = t - previous_t
            alpha = 1.0 if c.filter_tau <= 0 else -math.expm1(-dt / c.filter_tau)
            self.filtered_touch += alpha * (touch - self.filtered_touch)
            self.filtered_wrench += alpha * (self.compensated - self.filtered_wrench)
        if phase == 'tare':
            # Tracking a changing bias during tare must not pollute later load.
            self.filtered_wrench = self.compensated.copy()
            return 'pending'
        if not self.calibrated:
            return 'pending'

        both = bool(np.all(self.filtered_touch >= c.touch_on))
        either = bool(np.any(self.filtered_touch >= c.touch_on))
        gap_ok = c.min_aperture <= aperture <= c.max_aperture
        load = self.filtered_wrench[2]
        if phase == 'release':
            unloaded = not either and abs(load) <= c.unloaded_load
            if self._elapsed('release', unloaded, t, c.release_window):
                self._released = True
                return 'released'
            return 'pending'
        if self._dropped:
            return 'dropped'
        if phase == 'lower':
            # The support surface can take the load before fingers open.
            if self._elapsed('loss', not both or not gap_ok, t, c.loss_window):
                self._dropped = True
                return 'dropped'
            return 'pending'
        if phase == 'close':
            if self._elapsed('contact', both and gap_ok, t, c.contact_window):
                self._contact_latched = True
                return 'contact'
            if self._elapsed('one_sided', either and not both, t, c.close_window):
                return 'one_sided'
            if self._elapsed('empty', not either, t, c.close_window):
                return 'empty'
            return 'pending'

        # A missing latch is a protocol violation: never declare stable without
        # the controller first obtaining bilateral contact in close.
        if not self._contact_latched:
            return 'pending'
        load_lost = self._stable_latched and load < c.unloaded_load
        lost = not both or not gap_ok or load_lost
        if self._elapsed('loss', lost, t, c.loss_window):
            self._dropped = True
            return 'dropped'
        abnormal = (np.linalg.norm(self.filtered_wrench[3:]) > c.torque_limit or
                    load > c.max_load)
        if self._elapsed('anomaly', abnormal, t, c.anomaly_window):
            return 'overload'
        good = both and gap_ok and not abnormal and c.min_load <= load <= c.max_load
        if self._elapsed('stable', good, t, c.stable_window):
            self._stable_latched = True
            return 'stable'
        return 'pending'
