"""Plot tool-center paths and position command tracking for one dynamic batch.

Run python -B motion_trace.py --seed 7 with Matplotlib installed. All coordinates
are in the workstation frame. Errors compare commanded and encoder-derived TCPs.
Neither object poses nor target distances enter this measurement.
"""
import argparse
import csv
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'M6_Integration'))
from pipeline import run, ws

COLORS = ('#0067b8', '#c54b1a')
SAMPLE_S = .010


class Recorder:
    """Sample at 100 Hz on the simulation clock, retaining the pipeline phase."""

    def __init__(self):
        root, _ = ws.robot()
        self.robot = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.fk = mj.MjData(self.robot)
        self.tips = [self.robot.site(arm+'/gripper').id for arm in ws.ARMS]
        self.encoders = None
        self.next_time = 0.
        self.rows = []

    def positions(self, joints):
        self.fk.qpos[:] = joints
        mj.mj_fwdPosition(self.robot, self.fk)
        return self.fk.site_xpos[self.tips] * 1000

    def __call__(self, m, d, phase):
        # The hook runs after mj_step. Position sensors sample at step start.
        time = round(d.time - m.opt.timestep, 9)
        if time + 1e-9 < self.next_time:
            return
        self.next_time += SAMPLE_S
        if self.encoders is None:
            self.encoders = [m.sensor('encoder/'+self.robot.joint(i).name).adr[0]
                             for i in range(self.robot.njnt)]
        measured = self.positions(d.sensordata[self.encoders])
        # Six hinges and two finger sliders per arm share seven actuator targets.
        targets = d.ctrl.reshape(2, 7)
        command = self.positions(np.c_[targets, targets[:, 6]].ravel())
        stage = 'Sorting'
        if phase == 'carry':
            stage = 'Bin carry'
        elif phase in ('landed', 'dispatch', 'exit'):
            stage = 'Dispatch'
        row = dict(time_s=time, phase=phase, stage=stage)
        for i, arm in enumerate(ws.ARMS):
            for label, point in (('encoder', measured[i]), ('command', command[i])):
                for axis, value in zip('xyz', point):
                    row[f'{arm}_{label}_{axis}_mm'] = value
            row[f'{arm}_command_tracking_mm'] = np.linalg.norm(measured[i]-command[i])
        self.rows.append(row)


def plot_paths(rows, title, output):
    fig = plt.figure(figsize=(10, 7), layout='constrained')
    ax = fig.add_subplot(projection='3d')
    for arm, color in zip(ws.ARMS, COLORS):
        xyz = np.array([[r[f'{arm}_encoder_{k}_mm'] for r in rows] for k in 'xyz'])
        ax.plot(*xyz, color=color, label=arm.title(), linewidth=1.6)
    ax.set(xlabel='X (mm)', ylabel='Y (mm)', zlabel='Z (mm)')
    ax.view_init(elev=30, azim=-65)
    ax.set_box_aspect((1.3, 1, .58), zoom=.9)
    ax.legend(loc='upper left', frameon=False)
    fig.suptitle('Encoder-derived tool-center paths  /  '+title)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def plot_tracking(rows, title, output):
    stages = list(dict.fromkeys(r['stage'] for r in rows))
    times = np.array([r['time_s'] for r in rows])
    masks = [np.array([r['stage']==stage for r in rows]) for stage in stages]
    fig, axes = plt.subplots(1, len(stages), squeeze=False, sharey=True,
                             figsize=(13, 4.6), layout='constrained',
                             width_ratios=[mask.sum()**.4 for mask in masks])
    for ax, stage, mask in zip(axes[0], stages, masks):
        for arm, color in zip(ws.ARMS, COLORS):
            error = np.array([r[f'{arm}_command_tracking_mm'] for r in rows])[mask]
            rms = np.sqrt(np.mean(error**2))
            ax.plot(times[mask], error, color=color, linewidth=1.2,
                    linestyle='-' if arm=='left' else '--',
                    label=f'{arm.title()} RMS {rms:.2f} mm')
        ax.set_title(stage, loc='left')
        ax.legend(frameon=False, fontsize=9, loc='upper right')
        ax.grid(axis='y', alpha=.2)
        ax.margins(x=.02, y=.35)
        ax.locator_params(axis='x', nbins=5)
        ax.spines[['top', 'right']].set_visible(False)
    axes[0, 0].set_ylim(bottom=0)
    axes[0, 0].set_ylabel('TCP command tracking error (mm)')
    fig.supxlabel('Simulation time (s)')
    fig.suptitle('Distance between commanded and encoder-derived tool centers  /  '+title)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=7)
    seed = parser.parse_args().seed
    out = HERE.parents[1]/'local_runs'/f'motion_{seed}'
    recorder = Recorder()
    report = run(seed, hook=recorder, out=out)
    rows = recorder.rows
    if not rows:
        raise RuntimeError(f"No TCP samples recorded. Pipeline error {report['error']}")
    with (out/'motion.csv').open('w', newline='', encoding='utf8') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    title = f'Seed {seed}' + ('' if report['ok'] else ' (failed run)')
    plot_paths(rows, title, out/'tcp_paths.png')
    plot_tracking(rows, title, out/'command_tracking.png')
    print(title, len(rows), 'samples in', out)
    if not report['ok']:
        print(report['error'])
        sys.exit(1)


if __name__ == '__main__':
    main()
