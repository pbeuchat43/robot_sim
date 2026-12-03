# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Vehicle-relative raw and filtered cone plots at the current monitor scale."""
import math
from PIL import Image, ImageDraw, ImageFont

from display_layers import draw_layers
from drive_canvas import pixbuf

SKY = '#101b23'
INK = '#dce7ec'
GRID = '#30414e'
MUTED = '#8da5b3'
CONE = '#53bbff'
PALE = '#f0bc70'
PACE = '#ff9248'
FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)


class ConePlot:
    """Same vehicle-centric scale for both data sources; one metre per grid square."""
    def __init__(self, size=(640,480)):
        width, height = size
        self.size = size
        self.cx, self.cy = width/2, height-47
        self.scale = (self.cy-25)/6
        self.bounds = 30,23,width-30,self.cy
        self.background = Image.new('RGB', size, SKY)
        pen = ImageDraw.Draw(self.background)
        half_span = int((self.cx-30)/self.scale)
        for y in range(-half_span, half_span+1):
            u = self.cx - y*self.scale
            pen.line((u, 23, u, self.cy), fill=GRID)
            if y:
                pen.text((u,self.cy+8), f'{abs(y)}', fill=MUTED, font=FONT, anchor='mt')
        for x in range(7):
            v = self.cy - x*self.scale
            pen.line((30,v,width-30,v), fill=GRID)
            pen.text((16,v), str(x), fill=MUTED, anchor='mm', font=FONT)
        pen.text((37,8), 'Forward (m)', fill=INK, font=FONT)
        pen.text((self.cx,height-17),'←  Left     ·     Right  →     (m)', anchor='mt', fill=MUTED, font=FONT)
        pen.polygon([(self.cx,self.cy-12),(self.cx-9,self.cy+8),(self.cx+9,self.cy+8)], fill=PALE)

    def segment(self, a, b):
        return tuple((self.cx-y*self.scale, self.cy-x*self.scale) for x,y in (a,b))

    def pace_pixel(self, reference):
        x,y = reference['xy']
        u,v = self.cx-y*self.scale, self.cy-x*self.scale
        return (u,v) if 30 <= u <= self.size[0]-30 and 23 <= v <= self.cy else None

    def draw(self, points, predicted, pace_reference=None, policy=None, layers=()):
        image = self.background.copy()
        pen = ImageDraw.Draw(image)
        for idx, (x,y) in enumerate(points):
            u, v = self.cx-y*self.scale, self.cy-x*self.scale
            if 30 <= u <= self.size[0]-30 and 23 <= v <= self.cy:
                retained = idx < len(predicted) and predicted[idx]
                pen.ellipse((u-5,v-5,u+5,v+5), outline=CONE, fill=None if retained else CONE, width=2)
        if pace_reference is not None:
            center = self.pace_pixel(pace_reference)
            distance = math.hypot(*pace_reference['xy'])
            label = f'Pace car · sim pose · {distance:.1f} m'
            if center is None:
                label += ' (off plot)'
            else:
                u,v = center
                s,c = math.sin(pace_reference['yaw_rad']),math.cos(pace_reference['yaw_rad'])
                # Vehicle forward projects up, vehicle left projects left.
                arrow = [(u-s*f-c*l,v-c*f+s*l) for f,l in ((15,0),(-9,8),(-5,0),(-9,-8))]
                pen.polygon(arrow,fill=PACE,outline=INK)
            pen.text((self.size[0]-31,8),label,fill=PACE,font=FONT,anchor='rt')
        if policy and layers:
            draw_layers(image,policy,layers,self.segment,1.,self.bounds)
        return pixbuf(image.tobytes(), *self.size)
