# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare original RGB captures from the three independent camera-radius drives on the irregular row."""
import argparse
import math
from pathlib import Path

from recorded_schema import decode_record

from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1]


def at_capture(path, number):
    with path.open() as stream:
        for record in map(decode_record,stream):
            if record['sequence'] == number:
                return record
    raise ValueError(f'Missing capture {number} in {path}')


def draw(batch, output):
    radii = (.5,1.,1.5)
    width, gutter, margin = 510, 16, 24
    height = round(width*720/1280)
    canvas = Image.new('RGB',(2*margin+3*width+2*gutter, height+151),'white')
    pen=ImageDraw.Draw(canvas)
    title=ImageFont.truetype('DejaVuSans-Bold.ttf',27)
    label=ImageFont.truetype('DejaVuSans-Bold.ttf',22)
    detail=ImageFont.truetype('DejaVuSans.ttf',18)
    pen.text((margin,12),'What the camera saw on the irregular right row',font=title,fill='#193544')
    pen.text((margin,52),'Original D455 captures at 10.80 s in each drive. The steering lookahead is 1.0 m in all three.',font=detail,fill='#3f5b65')
    for i,radius in enumerate(radii):
        record=decode_record((batch/f'single-row-irregular-{radius:.1f}.json').read_text())
        folder=ROOT/record['run']
        seq=325
        row=at_capture(folder/'frames.jsonl',seq)
        pan=math.degrees(at_capture(folder/'pan-truth.jsonl',seq)['pan_angle_rad'])
        if not math.isclose(row['simulation_time_s'],10.8,abs_tol=1e-5):
            raise ValueError('Expected matched 30 Hz timestamps')
        x=margin+i*(width+gutter)
        pen.text((x,84),f'{radius:.1f} m preview',font=label,fill='#193544')
        with Image.open(folder/f'rgb-{seq:04d}.png') as source:
            canvas.paste(source.convert('RGB').resize((width,height),Image.Resampling.LANCZOS),(x,116))
        side='left' if pan>=0 else 'right'
        observations=row['policy']['accepted_observation_count']
        pen.text((x,120+height),f'Shaft {abs(pan):.1f}° {side}   ·   {observations} accepted cone observations',font=detail,fill='#3f5b65')
    canvas.save(output,quality=92,subsampling=0)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch',type=Path,default=ROOT/'.local/camera-preview-study')
    parser.add_argument('--output',type=Path,default=ROOT/'docs/camera-preview-study/camera-views.jpg')
    args=parser.parse_args()
    draw(args.batch,args.output)
