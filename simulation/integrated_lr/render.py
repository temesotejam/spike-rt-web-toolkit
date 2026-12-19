"""Draw actual logged trajectories, not a planned or interpolated path."""
import argparse,csv,json,math
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path)
    a=p.parse_args();root=a.directory;summary=json.loads((root/'summary.json').read_text())
    source=Image.open(root/'course.png').convert('RGB')
    try:font=ImageFont.truetype("DejaVuSans.ttf",18)
    except OSError:font=ImageFont.load_default()
    for r in summary['cases']:
        key=r.get("case_key",f"{r['route']}_{r['forward']:g}_{r['controller_forward']:g}_{r['disturbance']}")
        with (root/(key+'.csv')).open() as f:
            points=[(int(float(z['time_us'])),float(z['x_px']),float(z['y_px'])) for z in csv.DictReader(f)]
        im=source.copy();d=ImageDraw.Draw(im)
        bounds=summary['geometry'][r['route']]['bounds'];d.rectangle(bounds,outline="#27914b",width=3)
        t=r['red']['time_us'] if r['red'] else float('inf')
        for part,color in (([(x,y) for ti,x,y in points if ti<=t],"#e36d19"), ([(x,y) for ti,x,y in points if ti>=t],"#007da8")):
            if len(part)>1:d.line(part,fill=color,width=3)
        for tag,color in (('red1_detected','#c51d4b'),('red2_stopped','#a000e8'),('music','#209647'),('failed','#bd2121')):
            for s in r['stages']:
                if s['stage']==tag:
                    x,y=s['x'],s['y'];d.ellipse((x-6,y-6,x+6,y+6),fill=color,outline='white',width=1)
        banner=Image.new('RGB',(im.width,im.height+44),'white');banner.paste(im,(0,44));draw=ImageDraw.Draw(banner)
        reason=(r['result'] or {}).get('reason','no red')
        draw.text((8,10),f"{key} | {'PASS' if r['success'] else 'FAIL'} | {reason} | orange: line trace / blue: grid",fill='#111',font=font)
        banner.save(root/(key+'_trajectory.png'))
if __name__=='__main__':main()
