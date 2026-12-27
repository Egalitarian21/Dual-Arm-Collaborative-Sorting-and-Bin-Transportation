"""Plot first-attempt wrist measurements without extra plotting dependencies."""
import csv
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]/'results'/'M2_ForceFeedback'
NAVY, TEAL, ORANGE, MUTED = '#15334a','#007d73','#be4925','#50687c'


def label(x,y,text,size=19,color=NAVY,anchor='la'):
    try:
        font = ImageFont.truetype('arial.ttf',size)
    except OSError:
        font = ImageFont.load_default(size)
    draw.text((x,y),text,font=font,fill=color,anchor=anchor)


def data(case):
    with (ROOT/f'{case}_1.csv').open() as f:
        return [r for r in csv.DictReader(f) if r['arm']=='left' and float(r['attempt'])==1
                and 2.06<=float(r['time_s'])<=2.98]


def x(row):
    return 115+round((float(row['time_s'])-2.06)*1100)


if __name__=='__main__':
    stable,drop = data('stable'),data('dropped')
    image = Image.new('RGB',(1200,690),'white')
    draw = ImageDraw.Draw(image)
    label(40,24,'Wrist force during a 42 mm test lift',34)
    label(42,75,'Left arm   /   40 g part   /   Medium size   /   500 Hz   /   First attempt',20,MUTED)
    for top,lo,hi,title,lines in [
        (155,7.5,9.5,'Measured vertical force including tool weight (N)',
         [(stable,'world_fz',NAVY)]),
        (414,-.15,.60,'Estimated payload after compensation and filtering (N)',
         [(stable,'filtered_fz',TEAL),(drop,'filtered_fz',ORANGE)])]:
        def y(v):
            return top+round(162*(hi-v)/(hi-lo))
        label(42,top-37,title,21)
        for i in range(5):
            value = lo+i*(hi-lo)/4
            draw.line((115,y(value),1127,y(value)),fill='#dde6ea')
            label(99,y(value),f'{value:.2f}',16,MUTED,'rm')
        for rows,key,color in lines:
            draw.line([(x(r),y(float(r[key]))) for r in rows],fill=color,width=4)
        if top==155:
            label(1130,top-36,'Normal lift',19,NAVY,'ra')
        else:
            label(806,top-36,'Normal lift',19,TEAL)
            label(951,top-36,'Injected grip loss',19,ORANGE)
            fault = x(drop[203])
            alarm = x(next(r for r in drop if r['state']=='dropped'))
            for xpos in (fault,alarm):
                draw.line((xpos,top,xpos,top+162),fill=ORANGE,width=1)
            label(alarm+14,y(.20),'Drop detected 68 ms after opening command',17,ORANGE)
    for i in range(10):
        label(115+110*i,608,f'{i/10:.1f}',17,MUTED,'mm')
    label(615,650,'Time since lift began (s)',20,NAVY,'mm')
    image.save(ROOT/'trace.png')
