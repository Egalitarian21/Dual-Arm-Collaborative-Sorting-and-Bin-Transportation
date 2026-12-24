"""Render one continuous 1x run from recorded MuJoCo states."""
import argparse
import csv
import json
from pathlib import Path

import imageio_ffmpeg as ff
import mujoco as mj
import numpy as np
from PIL import Image, ImageFont, ImageDraw

from scene import model, ARMS
from run import TESTS


def font(size):
    for name in ('arialbd.ttf', 'DejaVuSans-Bold.ttf'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


TITLE, BODY, SMALL = font(24), font(21), font(17)
NAVY, WHITE, AMBER = '#10283A', '#F4F9FC', '#FFD273'


def overlay(im, rec, result):
    draw = ImageDraw.Draw(im)
    config = TESTS[result['condition']]
    draw.rectangle((0, 0, 1280, 59), NAVY)
    title = 'RGB sorting' if result.get('mode') == 'vision' else 'Parcel sorting'
    if result.get('mode') == 'adaptive':
        title = 'RGB-D sorting'
    draw.text((24, 14), title, fill=WHITE, font=TITLE)
    draw.text((230, 18), f"{rec['sorted']} / 7 sorted", fill=AMBER, font=BODY)
    draw.text((455, 19), f"XY noise {config.sigma} mm    |    Release risk {config.slip:.0%}",
              fill=WHITE, font=SMALL)
    draw.text((1254, 16), f"Seed {result['seed']}     {float(rec['time_s']):05.2f} s     1x",
              anchor='ra', fill=WHITE, font=BODY)
    draw.rectangle((0, 633, 1280, 720), NAVY)
    draw.line((640, 647, 640, 706), fill='#4B6475', width=2)
    for index, name in enumerate(ARMS):
        x = 24 + index*640
        phase, step = rec[name+'_phase'], int(rec[name+'_step'])
        event = rec[name+'_event']
        label = 'Red parcels' if step < 4 else 'Blue parcels'
        if phase in ('observe', 'idle', 'finish'):
            label = {'observe': 'Initial scan', 'idle': 'Standby', 'finish': 'Final check'}[phase]
        elif step == 7:
            label = 'Deliver to center'
        elif step == 8:
            label = 'Collect from center'
        heading = f'{name.upper()}    {label}'
        if phase not in ('observe', 'idle', 'finish'):
            heading = f'{name.upper()}    Step {step}   /   {label}'
        draw.text((x, 644), heading, fill=('#FFA29C', '#8CCBFF')[index], font=BODY)
        detail = phase.capitalize()
        if result.get('mode') == 'vision' and phase == 'observe':
            detail = 'Overhead RGB scan'
        if phase not in ('observe', 'idle', 'finish'):
            detail += f"    |    Attempt {rec[name+'_attempt']}"
        if result.get('mode') == 'adaptive' and rec[name+'_width_mm'] and phase not in ('idle','finish'):
            detail += f"    |    {rec[name+'_width_mm']} mm    {float(rec[name+'_yaw_deg']):+.1f}°"
        if event != 'none':
            detail += '    |    ' + event.upper()
        draw.text((x, 679), detail, fill=AMBER if event != 'none' else WHITE, font=SMALL)


def render(folder, stills):
    result = json.loads((folder/'result.json').read_text())
    m = model(result['seed'] if result.get('mode') == 'adaptive' else None)
    d = mj.MjData(m)
    with np.load(folder/'states.npz') as state:
        poses, times = state['qpos'], state['time_s']
    with open(folder/'trace.csv', encoding='utf8') as f:
        rows = list(csv.DictReader(f))
    if len(poses) != len(rows) or not np.array_equal(times, [float(r['time_s']) for r in rows]):
        raise ValueError('State and trace timings differ. Rerun this seed with run.py.')
    opt = mj.MjvOption()
    opt.geomgroup[3:] = 0
    opt.sitegroup[:] = 0

    def snap(renderer, i, camera):
        d.qpos[:] = poses[i]
        mj.mj_forward(m, d)
        renderer.update_scene(d, camera=camera, scene_option=opt)
        return Image.fromarray(renderer.render())

    with mj.Renderer(m, 720, 1280) as renderer:
        if stills:
            # Locate actual events even if a different retry changes the timing.
            shots = {'initial': 0, 'end': len(rows)-1}
            for i, r in enumerate(rows):
                if r['left_phase'] == r['right_phase'] == 'carry':
                    shots.setdefault('parallel', i)
                if r['left_phase'] == 'release' and r['left_step'] == '7':
                    shots.setdefault('handoff', i)
                if r['right_step'] == '8' and r['right_phase'] == 'lift check':
                    shots.setdefault('retrieve', i)
                for arm in ARMS:
                    if r[arm+'_event'] == 'drop detected':
                        shots.setdefault('drop', i)
                    if r[arm+'_event'] == 'retry' and r[arm+'_phase'] == 'lift':
                        shots.setdefault('retry', i)
            for name, i in shots.items():
                im = snap(renderer, i, 'main')
                overlay(im, rows[i], result)
                im.save(folder/(name+'.png'))
            return

        output = ff.write_frames(str(folder/'demo.mp4'), (1280, 720), fps=25, codec='libx264',
                                 quality=8, macro_block_size=1, output_params=['-movflags', '+faststart'])
        output.send(None)
        try:
            for i in range(0, len(rows), 2):
                im = snap(renderer, i, 'main')
                overlay(im, rows[i], result)
                output.send(im.tobytes())
        finally:
            output.close()


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('folder', type=Path, nargs='?', default=Path('evaluation/nominal/5058'))
    p.add_argument('--stills', action='store_true', help='capture events present in this run')
    args = p.parse_args()
    render(args.folder, args.stills)
