"""Plot the recorded M3 E4 traces without requiring a plotting package."""
import csv
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import numpy as np

ROOT = Path(__file__).resolve().parent
COLORS = ['#0067b8','#c54b1a']


def render():
    image = Image.new('RGB',(1440,900),'white')
    draw = ImageDraw.Draw(image)
    def label(x,y,s,size=21,color='#193049',anchor='lm'):
        try:
            font = ImageFont.truetype('arial.ttf',size)
        except OSError:
            font = ImageFont.load_default(size)
        draw.text((x,y),s,font=font,fill=color,anchor=anchor)

    label(78,53,'E4    /    Vertical wrist load during loaded transport',36)
    for i,side in enumerate(('Left','Right')):
        x = 1070+150*i
        draw.line((x,55,x+45,55),fill=COLORS[i],width=5)
        label(x+55,55,side,24)
    label(80,99,'Tare and acceleration compensated   /   2 ms samples   /   50 ms moving average for display only')
    for i,(case,title) in enumerate([('nominal','Both handles secured'),('drop','Right grip lost during transport')]):
        path = ROOT.parents[1]/'results'/'M3_CooperativeTransportation'/f'feedback_{case}_trace.csv'
        with path.open() as f:
            values = np.array([[float(r[k]) for k in ('time_s','left_tare_compensated_fz','right_tare_compensated_fz')]
                               for r in csv.DictReader(f)])
        top = 190+357*i
        label(80,top-34,title,27)
        label(1340,top-34,'Simulation time (s)',19,anchor='rm')
        x = 125+values[:,0]*87
        filtered = [np.convolve(v,np.ones(25)/25,'valid') for v in values[:,1:].T]
        hi = max(4,int(np.ceil(np.max(filtered))))
        lo = min(-1,int(np.floor(np.min(filtered))))
        def pos(y):
            return top+235*(hi-y)/(hi-lo)
        for y in range(lo,hi+1):
            draw.line((125,pos(y),1343,pos(y)),fill='#99afbe' if y==0 else '#dae3ea',width=2)
            label(110,pos(y),f'{y} N',18,anchor='rm')
        for tick in range(0,15,2):
            label(125+tick*87,top+258,str(tick),19,anchor='mm')
        for color,v in zip(COLORS,filtered):
            draw.line(list(zip(x[12:-12].tolist(),pos(v).tolist())),fill=color,width=3)
    label(80,861,'Seed 0    /    7 parts    /    Separate trials with independent time origins. See E4.csv for controller peaks.',20)
    image.save(ROOT.parents[1]/'results'/'M7_Evaluation'/'forces.png')


if __name__=='__main__':
    render()
