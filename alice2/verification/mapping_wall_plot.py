"""Draw matching X/Z projections of tagged outer paths from saved geometry."""
import argparse
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import numpy as np


def draw(prefix,output,baseline=None):
    seed=json.loads(Path(baseline or (str(prefix)+'-seed.json')).read_text())
    candidate=json.loads(Path(str(prefix)+'.json').read_text())
    image=Image.new('RGB',(2000,1700),'white'); pen=ImageDraw.Draw(image)
    font=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',26)
    small=ImageFont.truetype('C:/Windows/Fonts/arial.ttf',20)
    source=np.asarray(seed['inputSourceMesh']['positions']); low=source[:,[0,2]].min(axis=0); high=source[:,[0,2]].max(axis=0)
    pen.text((35,15),'Tagged outer print paths: same X/Z projection and scale',font=font,fill='black')
    for row,tag in enumerate((3,5)):
        for col,data in enumerate((seed,candidate)):
            left=65+col*990; top=100+row*790; width=900; height=700
            pen.text((left,top-40),(('Original Harmonic' if baseline else 'Starting layers') if col==0 else 'Full Map candidate')+f' | wall tag {tag}',font=font,fill='black')
            pen.rectangle((left,top,left+width,top+height),outline='#b0b0b0',width=1)
            def screen(p):
                q=(np.asarray(p)[[0,2]]-low)/(high-low)
                return (left+q[0]*width,top+(1-q[1])*height)
            for k,layer in enumerate(data['paths3D']):
                color=(int(25+120*k/len(data['paths3D'])),int(80+70*k/len(data['paths3D'])),175)
                for path in layer:
                    for piece in path['pieces']:
                        if piece['tag']==tag and len(piece['vertices'])>1:
                            pen.line([screen(path['positions'][i]) for i in piece['vertices']],fill=color,width=2)
            pen.text((left,top+height+8),f'X: {low[0]:.0f}–{high[0]:.0f} mm; Z: {low[1]:.0f}–{high[1]:.0f} mm',font=small,fill='#444444')
    image.save(output)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('prefix',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--baseline',type=Path)
    args=parser.parse_args();draw(args.prefix,args.output,args.baseline)
