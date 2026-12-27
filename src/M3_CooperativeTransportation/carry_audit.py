"""Read-only simulator metrics for the M3 experiment, outside motion control."""
import math
import numpy as np
from sensors import ws


class BinAudit:
    def __init__(self, d):
        self.start = self.high = float(d.body('bin').xpos[2])
        self.peak_tilt = 0.
        self.reference = {}

    def sample(self, d):
        b = d.body('bin')
        tilt = math.degrees(math.acos(float(np.clip(b.xmat[8], -1, 1))))
        self.peak_tilt = max(self.peak_tilt, tilt)
        self.high = max(self.high, float(b.xpos[2]))
        # Retain only the short observation window before the arms obscure
        # the handles. No simulator reference is returned to the controller.
        if len(self.reference) < round(1./ws.DT):
            self.reference[d.time] = [d.geom(a+'_handle').xpos.copy() for a in ws.ARMS]

    def score(self, d, result):
        p = d.body('bin').xpos
        arrived = bool(abs(p[1]-ws.OUT_Y) < .035 and abs(p[0]) < .04 and abs(p[2]-.0001) < .025)
        errors = [np.linalg.norm(np.asarray(frame['grips'])-self.reference[frame['time']],axis=1)
                  for frame in result['vision']]
        fixed = np.array([[s*ws.HANDLE_X,0.,ws.HANDLE_Z] for s in (-1,1)])
        baseline = [np.linalg.norm(fixed-self.reference[frame['time']],axis=1)
                    for frame in result['vision']]
        return dict(result, max_grip_error_mm=float(np.max(errors)*1000),
                    fixed_grip_error_mm=float(np.max(baseline)*1000),
                    tilt_deg=self.peak_tilt, bin_final=p.tolist(),
                    max_lift_m=self.high-self.start, arrived=arrived,
                    scored_success=bool(result['ok'] and arrived))
