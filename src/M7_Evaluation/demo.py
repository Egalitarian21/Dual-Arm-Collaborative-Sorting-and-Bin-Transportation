"""Render a deterministic, uncut, silent MuJoCo batch with force telemetry."""
import subprocess
import argparse
import shutil
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from evaluate import HERE,run
from pipeline import mj,ws,np
from sensors import Reader


def font(n):
    try:
        return ImageFont.truetype('arial.ttf',n)
    except OSError:
        return ImageFont.load_default(n)


class Recorder:
    def __init__(self,folder=HERE):
        self.r = None
        self.frames = 0
        self.f = [font(i) for i in (17,21,28)]
        folder.mkdir(parents=True,exist_ok=True)
        self.out = folder/'demo.mp4'
        self.loads = np.zeros(2)
        self.bias = np.zeros(2)
        ffmpeg = shutil.which('ffmpeg')
        if not ffmpeg:
            from imageio_ffmpeg import get_ffmpeg_exe
            ffmpeg = get_ffmpeg_exe()
        self.pipe = subprocess.Popen([ffmpeg,'-v','error','-y','-f','rawvideo','-pix_fmt','rgb24',
            '-s','1280x720','-r','25','-i','-','-an','-c:v','libx264','-threads','4','-crf','17',
            '-pix_fmt','yuv420p','-movflags','+faststart',str(self.out)],stdin=subprocess.PIPE)

    def __call__(self,m,d,phase):
        if self.r is None:
            self.r = mj.Renderer(m,720,1280)
            self.opt = mj.MjvOption()
            self.opt.geomgroup[3:] = 0
            self.opt.sitegroup[:] = 0
            self.readers = [Reader(m,d,a) for a in ws.ARMS]
        load = np.array([r.read()[-1][2] for r in self.readers])
        if d.time<.15:
            self.bias = load
        self.loads += .06*(load-self.bias-self.loads)
        if d.time < self.frames*.08:
            return
        self.r.update_scene(d,camera='main',scene_option=self.opt)
        picture = Image.fromarray(self.r.render())
        g = ImageDraw.Draw(picture)
        ink = '#101f30'
        g.rectangle((0,0,1280,87),fill=ink)
        g.text((36,14),'Dual-arm sorting and bin transportation',fill='white',font=self.f[2])
        g.text((37,53),'AIR 5058    /    Group 40     •     MuJoCo     /     Seed 7',fill='#aed3ea',font=self.f[0])
        g.text((1240,28),f'{d.time:05.2f} s     /     2x',fill='white',anchor='ra',font=self.f[1])
        g.rectangle((0,635,1280,720),fill=ink)
        for a,(arm,color) in enumerate(zip(('LEFT','RIGHT'),('#72baff','#ff9083'))):
            x = 38+236*a
            g.text((x,647),arm+' WRIST',fill=color,font=self.f[0])
            g.text((x,673),f'{self.loads[a]:+.2f} N',fill='white',font=self.f[2])
            g.rectangle((x+112,684,x+203,693),fill='#33465a')
            g.rectangle((x+112,684,x+112+min(91,abs(self.loads[a])*26),693),fill=color)
        stage = {'inspect':'RGB-D inspection','carry':'Joint carry','dispatch':'Outfeed',
                 'exit':'Exit verification','landed':'Landing check','advance':'Tracking',
                 'scan':'Batch scan'}.get(phase,'Sorting')
        if stage=='Joint carry' and self.r:
            self.carry_frame = picture.copy()
        g.text((550,646),stage,fill='#82e1c8',font=self.f[1])
        g.text((550,677),phase.replace('+','   /   ').upper(),fill='white',font=self.f[1])
        # Count correct containment for the video overlay only.
        b = d.body('bin')
        counts = [0,0]
        for i in range(7):
            x,y,z = b.xmat.reshape(3,3).T@(d.body(f'cube{i}').xpos-b.xpos)
            side = int(x>0)
            if abs(x)<.14 and abs(y)<.085 and .005<z<.038 and (m.geom(f'color{i}').rgba[0]>.5)==side:
                counts[side]+=1
        g.text((1240,646),'IN BIN',fill='#aed3ea',font=self.f[0],anchor='ra')
        g.text((1240,673),f'{sum(counts)} / 7',fill='white',font=self.f[2],anchor='ra')
        self.pipe.stdin.write(picture.tobytes())
        self.frames += 1

    def close(self):
        if self.r:
            self.r.close()
        self.pipe.stdin.close()
        assert self.pipe.wait()==0


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--vary-bin',action='store_true')
    parser.add_argument('--out',type=Path)
    args = parser.parse_args()
    folder = args.out or (HERE.parents[1]/'local_runs'/'shifted_demo' if args.vary_bin else None)
    recorder = Recorder(folder or HERE)
    try:
        report = run(7,hook=recorder,out=folder or HERE.parents[1]/'results'/'M7_Evaluation'/'demo',vary_bin=args.vary_bin)
    finally:
        recorder.close()
    assert report['ok'],report['error']
    print(recorder.frames,report['seconds'],report['final'])
