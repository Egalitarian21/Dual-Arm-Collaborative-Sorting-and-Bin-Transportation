"""Autonomous model-based sorting. No cube poses are written after initialization."""
import argparse
import csv
import json
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import mujoco as mj
import numpy as np

from scene import ARMS, HOME, CENTER, BINS, DT, model, initialize, ik, layout, parcel_layout
from vision import DetectionError, Overhead, ParcelCamera


@dataclass(frozen=True)
class Condition:
    # sigma per axis in mm, probability of premature release, attempts per transfer
    sigma: float
    slip: float
    cap: int = 4
    samples: int = 5
    parallel: bool = True


TESTS = {
    'nominal': Condition(3, .12),
    'clean': Condition(0, 0),
    'noise': Condition(12, 0),
    'slip': Condition(0, .30),
    'combined': Condition(12, .30),
    'no_retry': Condition(3, .12, cap=1),
    'serial': Condition(3, .12, parallel=False),
    'three_tries': Condition(3, .12, cap=3),
    'single_frame': Condition(12, .30, samples=1),
}
OPEN, CLOSE, HIGH = .037, .014, .126
CONTROL_DT = .01
SUBSTEPS = round(CONTROL_DT / DT)
STRIP = .10
# The camera housings extend inward beyond the tool centers.
INNER_LANE = .165
# At full opening the pad centers are 66.4 mm apart. Each pad is 8 mm thick.
OPEN_GAP_MM = 58.4


def grasp_samples(cfg, width_mm):
    """Keep the single-sample ablation, otherwise budget for lateral clearance."""
    if cfg.samples == 1:
        return 1
    margin = (OPEN_GAP_MM-width_mm)/2
    return max(cfg.samples, int(np.ceil((2.8*cfg.sigma/margin)**2)))


def table(path, rows):
    if rows:
        with open(path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


class Unreachable(Exception):
    pass


class Arm:
    """Each yield hands a single control interval to the shared simulation clock."""

    def __init__(self, trial, side):
        self.trial = trial
        self.side = side
        self.name = ARMS[side]
        self.tip = trial.d.site(self.name + '/gripper').xpos
        self.cmd = HOME[side].copy()
        self.yaw = self.grasp_yaw = 0.
        self.grasp_size = np.full(3, .036)
        self.ctrl = trial.d.ctrl[7*side:7*side+7]
        self.limits = trial.m.jnt_range[8*side:8*side+6]
        self.pads = [trial.d.geom(f'{self.name}/pad{i}').xpos for i in range(2)]
        self.phase = 'idle'
        self.event = 'none'
        self.step = self.attempt = 0
        self.cube = -1
        self.target = None
        self.failure = None

    def hold(self, phase, seconds, grip=OPEN):
        self.phase = phase
        self.ctrl[6] = grip
        for _ in range(round(seconds / CONTROL_DT)):
            yield

    def move(self, xy, z, phase, grip=OPEN, yaw=None):
        start = self.cmd.copy()
        start_yaw = self.yaw
        yaw = start_yaw if yaw is None else yaw
        dest = np.array([*xy, z])
        distance = np.linalg.norm(dest - start)
        duration = max(.43, distance*2.95 + .19, abs(yaw-start_yaw)*.65)
        if self.step == 7 and phase == 'carry':
            # Allow the elbow to extend near the far edge of the workspace.
            duration = max(duration, 1.18)
        ticks = round(duration / CONTROL_DT)
        self.phase = phase
        self.ctrl[6] = grip
        for j in range(1, ticks+1):
            t = j / ticks
            blend = t**3 * (10 + t*(-15 + 6*t))
            point = start + (dest-start) * blend
            angle = start_yaw + (yaw-start_yaw)*blend
            try:
                q = np.asarray(ik(self.side, point, angle))
            except ValueError as exc:
                raise Unreachable from exc
            if np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1]):
                raise Unreachable
            self.cmd = point
            self.yaw = angle
            self.ctrl[:6] = q
            yield

    def parked(self):
        sign = 2*self.side - 1
        return (np.linalg.norm(self.tip - HOME[self.side]) < .008
                and all(sign * pad[0] > STRIP + .02 for pad in self.pads))

    def park(self, phase='park'):
        yield from self.move(HOME[self.side, :2], HOME[self.side, 2], phase)
        yield from self.hold('check clearance', .20)
        if not self.parked():
            self.failure = 'park error'
        self.phase = 'idle'

    def observe(self, ids):
        # Paired draws for each (layout, transfer, attempt) across all conditions.
        cfg = self.trial.cfg
        key = [self.trial.seed, self.step, self.attempt-1, 5058]
        rng = np.random.default_rng(key)
        ids = sorted(ids)
        self.phase = 'rescan' if self.attempt > 1 else 'scan'
        total = np.zeros((len(ids), 2))
        for frame in range(cfg.samples):
            if frame:
                yield from self.hold(self.phase, .02)
            xy = np.array([self.trial.pickup_xy(i) for i in ids])
            total += xy + rng.normal(0, cfg.sigma * .001, xy.shape)
            if frame == 0:
                # Draw before additional frames so ablations share release events.
                release = rng.random() < cfg.slip
        positions = total / cfg.samples
        costs = np.linalg.norm(positions - self.tip[:2], axis=1)
        if self.step <= 6:
            inner = np.abs(positions[:, 0]) < INNER_LANE
            if self.trial.owner not in (None, self.name):
                if not inner.all():
                    costs[inner] = np.inf
            elif self.trial.mode != 'base' and self.trial.cfg.parallel and inner.any():
                # Start competing inner pickups early while the other arm can
                # still work on an outer parcel. Break ties by travel distance.
                costs[~inner] = np.inf
        nearest = np.argmin(costs)
        self.cube = ids[nearest]
        self.samples = cfg.samples
        if self.trial.adaptive:
            width_mm = self.trial.camera.sizes[self.cube][1] * 1000
            self.samples = grasp_samples(cfg, width_mm)
            for _ in range(cfg.samples, self.samples):
                yield from self.hold('refine position', .02)
                total[nearest] += self.trial.pickup_xy(self.cube) + rng.normal(0, cfg.sigma*.001, 2)
            positions[nearest] = total[nearest] / self.samples
        return positions[nearest], release

    def attempt_pick(self, xy, release):
        if self.trial.adaptive:
            self.grasp_yaw = self.trial.camera.yaws[self.cube]
            self.grasp_size = self.trial.camera.sizes[self.cube]
        _, width, height = self.grasp_size
        close = width/2 - .004 if self.trial.adaptive else CLOSE
        grasp_z = height/2 + .002 if self.trial.adaptive else .020
        yield from self.move(xy, HIGH, 'approach', yaw=self.grasp_yaw)
        yield from self.move(xy, grasp_z, 'descend')
        yield from self.hold('align', .15)
        yield from self.hold('close', .27, close)
        yield from self.move(xy, .078, 'lift', close)
        cube = self.trial.cubes[self.cube]
        self.pre_release_z = float(cube[2])
        if release:
            self.event = 'early release'
            self.injected = True
        grip = OPEN if release else close
        yield from self.move(xy, HIGH, 'lift check', grip)
        yield from self.hold('verify', .12, grip)
        # Read lift height and gripper aperture as simulated object/grip sensors.
        self.lift_z = float(cube[2])
        if self.lift_z < .085 or self.trial.d.qpos[8*self.side+6] < width/2:
            status = 'drop' if self.pre_release_z > .045 else 'miss'
            self.event = status + ' detected'
            yield from self.hold('relocalize', .38)
            return status
        yield from self.move(self.target, HIGH, 'carry', close, yaw=0.)
        if self.step <= 6 and self.trial.owner == self.name and abs(self.tip[0]) > INNER_LANE:
            self.trial.owner = None
        if cube[2] < .085 or np.linalg.norm(cube[:2] - self.tip[:2]) > .04:
            self.event = 'lost in transit'
            yield from self.hold('relocalize', .38)
            return 'transit loss'
        place_z = height/2 + .006 if self.trial.adaptive else .024
        yield from self.move(self.target, place_z, 'lower', close)
        yield from self.hold('settle', .14, close)
        yield from self.hold('release', .28)
        yield from self.move(self.target, HIGH, 'withdraw')
        if not self.trial.placed(self.cube, self.target):
            self.event = 'placement error'
            yield from self.hold('relocalize', .32)
            return 'misplaced'
        return 'placed'

    def transfer(self, step, ids, target):
        self.step, self.cube, self.target = step, -1, target
        status = None
        for self.attempt in range(1, self.trial.cfg.cap+1):
            self.event = 'none' if self.attempt == 1 else 'retry'
            start = self.trial.d.time
            if self.attempt > 1 and self.trial.camera:
                # Move the wrist out of the top camera's line of sight.
                expected = target if status == 'misplaced' else self.trial.pickup_xy(self.cube)
                scan_y = .19 if 0 <= expected[1] < .12 else -.165
                # After a placement error the lane may already belong to the
                # other arm. Keep both observation poses on the outer side.
                scan_x = expected[0]
                if step <= 6 and self.trial.owner != self.name:
                    scan_x = (2*self.side-1)*max(.225, abs(expected[0]))
                yield from self.move([scan_x, scan_y], HIGH, 'clear view', yaw=0.)
                other_positions = [xy for i, xy in self.trial.camera.xy.items()
                                   if i != self.cube and i not in self.trial.targets
                                   and self.trial.camera.colors[i] == self.trial.camera.colors[self.cube]]
                try:
                    self.trial.camera.reacquire(self.trial.d, self.cube, expected, other_positions)
                except DetectionError:
                    yield from self.move([scan_x, -scan_y], HIGH, 'alternate view')
                    self.trial.camera.reacquire(self.trial.d, self.cube, expected, other_positions)
            xy, release = yield from self.observe(ids)
            ids = {self.cube}
            cube = self.trial.cubes[self.cube]
            bias = np.linalg.norm(xy - cube[:2]) * 1000
            if step <= 6 and abs(xy[0]) < INNER_LANE:
                while self.trial.owner not in (None, self.name):
                    if self.trial.failed():
                        return
                    yield from self.hold('wait for lane', CONTROL_DT)
                self.trial.owner = self.name
            self.injected = False
            self.pre_release_z = self.lift_z = 0.
            try:
                status = yield from self.attempt_pick(xy, release)
            except Unreachable:
                status = 'unreachable'
            error = np.linalg.norm(cube[:2] - target) * 1000
            self.trial.events.append(dict(
                step=step, arm=self.name, cube=self.cube, attempt=self.attempt,
                start_s=round(start, 3), end_s=round(self.trial.d.time, 3),
                samples=self.samples, noise_mm=round(float(bias), 3),
                early_release=int(self.injected), pre_release_z_mm=round(self.pre_release_z*1000, 2),
                lift_z_mm=round(self.lift_z*1000, 2), target_x=target[0], target_y=target[1],
                final_xy_error_mm=round(float(error), 3), result=status))
            if self.trial.adaptive:
                self.trial.events[-1].update(
                    grasp_yaw_deg=round(float(np.rad2deg(self.grasp_yaw)), 2),
                    width_mm=round(self.grasp_size[1]*1000),
                    close_command_mm=round(self.grasp_size[1]*500-4, 2),
                    grasp_z_mm=round(self.grasp_size[2]*500+2, 2))
            if status == 'placed':
                self.event = 'none'
                self.trial.targets[self.cube] = target
                if step <= 6 and self.trial.owner == self.name:
                    self.trial.owner = None
                return
            if status == 'unreachable':
                break
        self.failure = status
        self.phase = 'failed'
        self.event = status

    def local_sort(self, ids):
        for index in range(len(ids)):
            if self.trial.failed():
                return
            step = 1 + 3*self.side + index
            yield from self.transfer(step, ids, BINS[self.side][index])
            if self.trial.failed():
                return
            ids.remove(self.cube)
        yield from self.park()


class Trial:
    def __init__(self, seed, condition, out, save=False, verbose=False, mode='base'):
        self.seed, self.condition, self.out = seed, condition, Path(out)
        self.mode = mode
        self.folder = self.out/condition/str(seed)
        self.camera = None
        self.cfg = TESTS[condition]
        self.adaptive = mode == 'adaptive'
        self.sizes, self.yaws = parcel_layout(seed) if self.adaptive else (np.full((7,3), .036), None)
        self.m = model(seed if self.adaptive else None)
        self.d = initialize(self.m, seed, self.yaws)
        self.cubes = [self.d.body(f'cube{i}').xpos for i in range(7)]
        rgb = np.array([self.m.geom(f'color{i}').rgba for i in range(7)])
        self.colors = (rgb[:, 2] > rgb[:, 0]).astype(int)
        self.arms = [Arm(self, side) for side in range(2)]
        self.trace, self.events, self.frames = [], [], []
        self.save, self.verbose = save, verbose
        self.blocked = False
        self.min_sep = 2.
        self.max_error = 0.
        self.targets = {}
        self.ticks = self.contact_ticks = 0
        self.release_time = self.entry_time = None
        self.owner = None
        self.viewer = None
        # Geometry ownership includes all links, fingers and contact pads.
        side_by_body = {name: i+1 for i, name in enumerate(ARMS)}
        self.geom_side = np.array([side_by_body.get(self.m.body(int(b)).name.split('/')[0], 0)
                                   for b in self.m.geom_bodyid])

    def failed(self):
        return next((arm.failure for arm in self.arms if arm.failure), None)

    def pickup_xy(self, i):
        return self.camera.xy[i] if self.camera else self.cubes[i][:2]

    def advance(self):
        mj.mj_step(self.m, self.d, SUBSTEPS)
        mj.mj_forward(self.m, self.d)
        self.ticks += 1
        left, right = self.arms
        self.min_sep = min(self.min_sep, float(np.linalg.norm(left.tip - right.tip)))
        if left.tip[0] > -STRIP and right.tip[0] < STRIP:
            self.blocked = True
        if self.d.ncon:
            owners = self.geom_side[self.d.contact.geom]
            if np.any(owners[:, 0] * owners[:, 1] == 2):
                self.contact_ticks += 1
        if left.phase == 'clear' and left.tip[0] < -STRIP and self.release_time is None:
            self.release_time = self.d.time
        if right.step == 8 and right.tip[0] < STRIP and self.entry_time is None:
            self.entry_time = self.d.time
        if self.ticks % 2 == 0:
            self.record()
            if self.viewer is not None and self.viewer.is_running():
                self.viewer.sync()
                delay = self.started_at + self.d.time - time.monotonic()
                if delay > 0:
                    time.sleep(delay)

    def record(self):
        row = dict(time_s=round(self.d.time, 3), owner=self.owner or 'none')
        for arm in self.arms:
            prefix = arm.name + '_'
            if self.adaptive:
                row[prefix+'yaw_deg'] = round(float(np.rad2deg(arm.yaw)), 2)
                row[prefix+'width_mm'] = (round(self.camera.sizes[arm.cube][1]*1000)
                                          if arm.cube >= 0 else '')
            for field in ('step', 'attempt', 'phase', 'event', 'cube'):
                row[prefix+field] = getattr(arm, field)
            for key, point in (('', arm.tip), ('cmd_', arm.cmd)):
                for dim, val in zip('xyz', point):
                    row[prefix+key+dim] = round(float(val), 7)
            tracking = float(np.linalg.norm(arm.tip - arm.cmd) * 1000)
            self.max_error = max(self.max_error, tracking)
            row[prefix+'tracking_mm'] = round(tracking, 4)
            active = arm.cube >= 0 and arm.phase not in ('idle', 'finish')
            cube = self.cubes[arm.cube] if active else None
            for dim, j in zip('xyz', range(3)):
                row[prefix+'object_'+dim] = round(float(cube[j]), 7) if active else ''
            row[prefix+'to_cube_mm'] = round(float(np.linalg.norm(arm.tip-cube)*1000), 4) if active else ''
            row[prefix+'goal_mm'] = round(float(np.linalg.norm(cube[:2]-arm.target)*1000), 4) if active else ''
        row['sorted'] = sum(self.placed(i, xy) for i, xy in self.targets.items()
                            if not np.array_equal(xy, CENTER))
        self.trace.append(row)
        if self.save:
            self.frames.append(self.d.qpos.copy())

    def drive(self, *tasks):
        pending = list(tasks)
        while pending:
            active = []
            for task in pending:
                try:
                    next(task)
                    active.append(task)
                except StopIteration:
                    pass
            pending = active
            if pending:
                self.advance()
                if self.blocked or self.contact_ticks:
                    return 'shared overlap' if self.blocked else 'arm contact'
        return self.failed()

    def execute(self):
        left, right = self.arms
        failure = self.drive(*(a.hold('observe', .30) for a in self.arms))
        if failure:
            return failure
        for arm in self.arms:
            arm.phase = 'idle'
        if self.mode in ('vision', 'adaptive'):
            self.camera = ParcelCamera(self.m) if self.adaptive else Overhead(self.m)
            preview = self.folder/'detections.png' if self.save else None
            self.camera.initial_scan(self.d, self.cubes, preview)
        colors = self.camera.colors if self.camera else self.colors
        local = [{i for i in range(len(self.cubes))
                  if colors[i] == side and (self.pickup_xy(i)[0] > 0) == bool(side)}
                 for side in range(2)]
        remote = set(range(7)) - local[0] - local[1]
        if [len(ids) for ids in local] != [3, 3] or len(remote) != 1:
            return 'unexpected layout'
        tasks = [a.local_sort(ids) for a, ids in zip(self.arms, local)]
        if self.cfg.parallel:
            failure = self.drive(*tasks)
        else:
            failure = self.drive(tasks[0]) or self.drive(tasks[1])
        if failure:
            return failure
        if not right.parked() or not left.parked():
            return 'handoff blocked'
        self.owner = 'left'
        failure = self.drive(left.transfer(7, remote, CENTER)) or self.drive(left.park('clear'))
        if failure:
            return failure
        if not left.parked() or not self.placed(left.cube, CENTER) or self.release_time is None:
            return 'handoff blocked'
        self.owner = 'right'
        if self.camera:
            self.camera.reacquire(self.d, left.cube, CENTER)
        failure = self.drive(right.transfer(8, remote, BINS[1][3])) or self.drive(right.park())
        if failure:
            return failure
        self.owner = None
        return self.drive(*(arm.hold('finish', .65) for arm in self.arms))

    def placed(self, i, xy):
        center = self.cubes[i]
        if self.adaptive:
            half_extent = np.abs(self.d.body(f'cube{i}').xmat.reshape(3,3)[:2]) @ (self.sizes[i]/2)
            limit = [.054,.054] if np.array_equal(xy, CENTER) else [.0495,.047]
            if np.any(np.abs(center[:2]-xy) + half_extent > limit):
                return False
        return bool(np.linalg.norm(center[:2]-xy) < .025 and abs(center[2]-self.sizes[i,2]/2) < .003
                    and np.linalg.norm(self.d.qvel[16+6*i:19+6*i]) < .025)

    def show(self):
        import mujoco.viewer
        with mujoco.viewer.launch_passive(self.m, self.d, show_left_ui=False, show_right_ui=False) as viewer:
            self.viewer = viewer
            with viewer.lock():
                viewer.cam.type = mj.mjtCamera.mjCAMERA_FIXED
                viewer.cam.fixedcamid = self.m.camera('main').id
                viewer.opt.geomgroup[3:] = 0
                viewer.opt.sitegroup[:] = 0
            self.started_at = time.monotonic()
            return self.run()

    def run(self):
        try:
            reason = self.execute()
        except Unreachable:
            reason = 'unreachable'
        except DetectionError as exc:
            reason = str(exc)
        finally:
            if self.camera:
                self.camera.renderer.close()
        if self.ticks % 2:
            self.record()
        # Count at most one package per matching slot. The handoff pad is never a bin.
        final = []
        occupied = set()
        for i, position in enumerate(self.cubes):
            side = int(self.colors[i])
            bins = BINS[side]
            slot = int(np.argmin(np.linalg.norm(bins-position[:2], axis=1)))
            valid = self.placed(i, bins[slot]) and (side, slot) not in occupied
            if valid:
                occupied.add((side, slot))
            final.append(dict(cube=i, color=('red', 'blue')[side], nearest_slot=slot,
                              x=position[0], y=position[1], z=position[2],
                              speed_m_s=np.linalg.norm(self.d.qvel[16+6*i:19+6*i]), valid=int(valid)))
            if self.adaptive:
                body = self.d.body(f'cube{i}')
                final[-1].update(zip(('qw','qx','qy','qz'), body.xquat))
        sorted_n = len(occupied)
        accepted = [e for e in self.events if e['result'] == 'placed']
        gap = None if self.entry_time is None or self.release_time is None else self.entry_time-self.release_time
        if not reason and (sorted_n != 7 or len(accepted) != 8 or gap is None or gap <= 0):
            reason = 'final audit'
        row = dict(condition=self.condition, seed=self.seed, success=int(not reason), sorted=sorted_n,
                   duration_s=round(self.d.time, 3), steps=len({e['step'] for e in self.events}),
                   attempts=len(self.events), retries=sum(e['attempt'] > 1 for e in self.events),
                   injections=sum(e['early_release'] for e in self.events), reason=reason or 'complete',
                   min_tcp_separation_mm=round(self.min_sep*1000, 2), shared_overlap=int(self.blocked),
                   arm_contact_ticks=self.contact_ticks, handoff_gap_s=round(gap, 3) if gap is not None else '',
                   max_tracking_mm=round(self.max_error, 2))
        folder = self.folder
        folder.mkdir(parents=True, exist_ok=True)
        if self.mode != 'base':
            row['mode'] = self.mode
            row['lane_wait_s'] = round(.02 * sum(t[a+'_phase'] == 'wait for lane'
                                                  for t in self.trace for a in ARMS), 3)
        if self.camera:
            table(folder/'detections.csv', self.camera.log)
        if self.adaptive:
            parcels = [dict(cube=i, length_mm=round(x*1000), width_mm=round(y*1000),
                            height_mm=round(z*1000), yaw_deg=np.rad2deg(self.yaws[i]))
                       for i, (x,y,z) in enumerate(self.sizes)]
            table(folder/'parcels.csv', parcels)
        table(folder/'final.csv', final)
        table(folder/'attempts.csv', sorted(self.events, key=lambda e: (e['step'], e['attempt'])))
        table(folder/'trace.csv', self.trace)
        np.savetxt(folder/'initial_xy_m.csv', layout(self.seed), delimiter=',', header='x,y', comments='')
        if self.save:
            np.savez_compressed(folder/'states.npz', qpos=np.array(self.frames),
                                time_s=[r['time_s'] for r in self.trace])
        (folder/'result.json').write_text(json.dumps(row, indent=2), encoding='utf8')
        if self.verbose:
            for event in self.events:
                print(event)
        return row


def worker(args):
    return Trial(*args).run()


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--seed', type=int, default=5058)
    cli.add_argument('--condition', choices=TESTS, default='nominal')
    cli.add_argument('--mode', choices=('base', 'scheduled', 'vision', 'adaptive'), default='base')
    cli.add_argument('--out')
    cli.add_argument('--suite', action='store_true')
    cli.add_argument('--jobs', type=int, default=4)
    cli.add_argument('--verbose', action='store_true')
    cli.add_argument('--viewer', action='store_true', help='show a live single run')
    args = cli.parse_args()
    if args.out is None:
        args.out = 'evaluation' if args.mode == 'base' else args.mode + '_evaluation'
    if args.suite and args.viewer:
        cli.error('--viewer requires a single trial')
    if args.suite:
        trials = [(seed, c, args.out, seed == args.seed and c == 'nominal', False, args.mode)
                  for c in TESTS for seed in range(args.seed, args.seed+10)]
        with ProcessPoolExecutor(args.jobs) as pool:
            rows = list(pool.map(worker, trials))
        table(Path(args.out)/'summary.csv', rows)
        for c in TESTS:
            print(c, sum(r['success'] for r in rows if r['condition'] == c), '/ 10')
    else:
        trial = Trial(args.seed, args.condition, args.out, True, args.verbose, args.mode)
        print(trial.show() if args.viewer else trial.run())


if __name__ == '__main__':
    main()
