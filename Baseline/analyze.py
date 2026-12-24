"""Recalculate metrics and physical trajectory plots from CSV logs."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from run import TESTS, table

RED, BLUE, NAVY, GOLD = '#C74239', '#1466BC', '#142C43', '#EAAF37'
LABELS = ['Nominal', 'Clean', 'High noise', 'Frequent release', 'Combined',
          'No retries', 'Serial', 'Three attempts', 'Combined, one sample']


def rows(path):
    with open(path, encoding='utf8') as f:
        return list(csv.DictReader(f))


def vec(data, col):
    return np.array([float(r[col]) if r[col] else np.nan for r in data])


def compare_modes(base, scheduled, vision):
    """Compare the same nominal layouts, including any unsuccessful trials."""
    paired = {}
    for batch in (Path('.'), Path('holdout')):
        for name, root in [('base', base), ('scheduled', scheduled), ('vision', vision)]:
            for row in rows(root/batch/'summary.csv'):
                if row['condition'] != 'nominal':
                    continue
                seed = row['seed']
                folder = root/batch/'nominal'/seed
                trial = paired.setdefault(seed, dict(seed=seed))
                if name+'_success' in trial:
                    raise ValueError(f'Duplicate seed {seed} in {root}')
                trial[name+'_success'] = int(row['success'])
                trial[name+'_s'] = float(row['duration_s'])
                if name == 'base':
                    trace = rows(folder/'trace.csv')
                    count = sum(t[a+'_phase'] == 'wait for lane' for t in trace for a in ('left','right'))
                    trial[name+'_wait_s'] = round(count*.02, 3)
                else:
                    trial[name+'_wait_s'] = float(row['lane_wait_s'])
                if name == 'vision':
                    truth = np.loadtxt(folder/'initial_xy_m.csv', delimiter=',', skiprows=1)
                    hits = rows(folder/'detections.csv')[:7]
                    errors = []
                    for hit in hits:
                        pos = np.array([float(hit['x_m']), float(hit['y_m'])])
                        errors.append(np.linalg.norm(pos-truth[int(hit['cube'])])*1000)
                    trial['initial_mean_mm'] = round(float(np.mean(errors)), 4) if len(hits)==7 else ''
    if any(any(name+'_success' not in r for name in ('base', 'scheduled', 'vision'))
           for r in paired.values()):
        raise ValueError('Experiments must have identical seed sets')
    table(vision/'paired.csv', list(paired.values()))


def summarize(base, summary):
    metrics = []
    for name, cfg in TESTS.items():
        group = [r for r in summary if r['condition'] == name]
        successes = [r for r in group if r['success'] == '1']
        duration = vec(successes, 'duration_s')
        attempts = [e for r in group for e in rows(base/name/r['seed']/'attempts.csv')]
        accepted = [e for e in attempts if e['result'] == 'placed']
        samples = sorted({int(e['samples']) for e in attempts})
        metrics.append(dict(
            condition=name, sigma_mm=cfg.sigma, release_probability=cfg.slip,
            samples='/'.join(map(str, samples)), max_attempts=cfg.cap, parallel=int(cfg.parallel),
            completed=len(successes), trials=len(group),
            mean_success_s=round(duration.mean(), 3) if len(duration) else '',
            sd_success_s=round(duration.std(ddof=1), 3) if len(duration)>1 else '',
            mean_accepted_xy_mm=round(vec(accepted, 'final_xy_error_mm').mean(), 3) if accepted else '',
            detected_drops=sum(e['result']=='drop' for e in attempts),
            misses=sum(e['result']=='miss' for e in attempts),
            recovered=sum(int(e['attempt'])>1 for e in accepted),
            contact_ticks=int(vec(group, 'arm_contact_ticks').sum()),
            shared_overlaps=int(vec(group, 'shared_overlap').sum())))
    table(base/'metrics.csv', metrics)
    return metrics


def style(ax):
    ax.spines[['top', 'right']].set_visible(False)
    ax.grid(axis='y', alpha=.18)
    ax.set_axisbelow(True)


def comparisons(base, summary, metrics):
    fig, (a, b) = plt.subplots(1, 2, figsize=(12, 5), layout='constrained')
    colors = [BLUE]*5 + ['#8499AC']*4
    scores = [r['completed'] for r in metrics]
    bars = a.barh(LABELS, scores, color=colors, height=.65)
    a.invert_yaxis()
    a.set_xlim(0, 11)
    a.set_xticks([0, 2, 4, 6, 8, 10])
    a.bar_label(bars, padding=4)
    a.set_title('Completed trials out of 10', loc='left', weight='bold')
    a.spines[['top','right','left']].set_visible(False)
    for name, color in [('serial', '#8499AC'), ('nominal', BLUE)]:
        group = [r for r in summary if r['condition'] == name]
        times = [float(r['duration_s']) if r['success']=='1' else np.nan for r in group]
        label = 'Serial' if name == 'serial' else 'Parallel'
        b.plot([r['seed'] for r in group], times, 'o-', label=label, lw=2, color=color)
    b.set_ylabel('Simulation time (s)')
    b.set_xlabel('Layout seed')
    b.tick_params(axis='x', rotation=45)
    b.set_title('Completion time under nominal noise', loc='left', weight='bold')
    b.legend(frameon=False)
    style(b)
    fig.savefig(base/'comparison.png', dpi=170)
    plt.close(fig)


def trajectories(base, log):
    fig = plt.figure(figsize=(9, 6))
    ax = fig.add_subplot(projection='3d')
    for arm, color in [('left', RED), ('right', BLUE)]:
        xyz = np.array([vec(log, arm+'_'+k) for k in 'xyz'])*1000
        ax.plot(*xyz, color=color, lw=1.8, label=arm.title()+' arm')
    ax.scatter(0, 50, 18, c='#C8800A', marker='D', s=60, label='Handoff')
    ax.set(xlabel='X (mm)', ylabel='Y (mm)', zlabel='Z (mm)', zlim=(0,160))
    ax.set_box_aspect((1.4,1,.55), zoom=1.04)
    ax.view_init(27, -65)
    ax.legend(loc='upper center', ncol=3, frameon=False)
    fig.savefig(base/'paths_3d.png', dpi=180, bbox_inches='tight', pad_inches=.3)
    plt.close(fig)


def plot_steps(base, log, key, ylabel):
    fig, axes = plt.subplots(4, 2, figsize=(12, 9.6), sharey=True, layout='constrained')
    for step, ax in enumerate(axes.flat, 1):
        arm = 'left' if step in (1, 2, 3, 7) else 'right'
        group = [r for r in log if int(r[arm+'_step']) == step
                 and r[arm+'_phase'] not in ('idle','finish')]
        style(ax)
        ax.set_title(f'Transfer {step}    {arm.title()} arm', loc='left', fontsize=11, weight='bold')
        if not group:
            ax.text(.5, .5, 'Not reached', ha='center', transform=ax.transAxes)
            continue
        time = vec(group, 'time_s')
        time -= time[0]
        ax.plot(time, vec(group, arm+'_'+key+'_mm'), lw=1.6, color=RED if arm=='left' else BLUE)
        fault = [r[arm+'_event'] not in ('none','retry') for r in group]
        ax.fill_between(time, 0, 1, where=fault, transform=ax.get_xaxis_transform(),
                        color=GOLD, alpha=.28, linewidth=0)
        for t, prev, curr in zip(time[1:], group, group[1:]):
            if prev[arm+'_attempt'] != curr[arm+'_attempt']:
                ax.axvline(t, color='#A56600', linestyle='--', lw=1.2)
        ax.set_xlim(0, max(.02, time[-1]))
    fig.supxlabel('Time since transfer started (s)     |     Gold = fault detected or injected     |     Dashed = retry', fontsize=11)
    fig.supylabel(ylabel, fontsize=12)
    fig.savefig(base/(key+'.png'), dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=Path('evaluation'))
    parser.add_argument('--seed', type=int, help='nominal trial for the trajectory figures')
    parser.add_argument('--compare', nargs=2, type=Path, metavar=('BASE', 'SCHEDULED'),
                        help='pair two batches from base and scheduled with the vision output')
    args = parser.parse_args()
    base = args.out
    if args.compare:
        compare_modes(*args.compare, base)
    summary = rows(base/'summary.csv')
    metrics = summarize(base, summary)
    for row in metrics:
        print(row['condition'], row['completed'], '/', row['trials'], 'mean successful time', row['mean_success_s'])
    seed = args.seed if args.seed is not None else min(int(r['seed']) for r in summary)
    log = rows(base/'nominal'/str(seed)/'trace.csv')
    plt.rcParams.update({'font.family':['Arial','DejaVu Sans'], 'text.color':NAVY,
                         'axes.labelcolor':NAVY, 'xtick.color':NAVY, 'ytick.color':NAVY})
    comparisons(base, summary, metrics)
    trajectories(base, log)
    for key, label in [('tracking', 'Tool to commanded position (mm)'),
                       ('to_cube', 'Tool to active package center (mm)'),
                       ('goal', 'Package to destination in the table plane (mm)')]:
        plot_steps(base, log, key, label)


if __name__ == '__main__':
    main()
