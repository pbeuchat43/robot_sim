# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Capture-matched policy geometry and driver command selection."""
from PIL import ImageDraw

from manual_ipc import MAX_SPEED_M_PER_S, MAX_STEERING_RAD

STALE_NS = 250_000_000
LAYERS = (
    ('edges', 'Delaunay graph', '#90a9d7'),
    ('gates', 'Chosen gates', '#ffbe66'),
    ('boundary', 'One-sided boundary', '#fb82d1'),
    ('path', 'Chosen centerline', '#50f1ab'),
    ('target', 'Pursuit target', '#ffef63'),
)


class CaptureHistory:
    """Keep a bounded image window while perception finishes behind the camera."""
    def __init__(self):
        self.frames = {}
        self.decisions = {}

    @staticmethod
    def _store(store, packet, value):
        identity = packet['sequence'], packet['acquisition_ns']
        store[identity] = value
        if len(store) > 10:
            del store[next(iter(store))]

    def add_frame(self, packet, pixels):
        self._store(self.frames, packet, (packet, pixels))

    def add_policy(self, packet):
        self._store(self.decisions, packet, packet)

    def display(self, now, max_age, overlays):
        if not self.frames:
            return None, None, None
        if overlays:
            for identity in reversed(self.frames):
                if now - identity[1] > max_age:
                    break
                if identity in self.decisions:
                    sample, image = self.frames[identity]
                    return sample, image, self.decisions[identity]
        sample, image = self.frames[next(reversed(self.frames))]
        return sample, image, None


def current_policy_command(packet, now, epoch, reset, policy_reset=0, odometry_mode='vio', odometry_epoch=0):
    if not packet or not packet.get('autonomous') or packet.get('authority_epoch') != epoch:
        return None
    if (packet.get('policy_reset_id',0) != policy_reset or packet.get('odometry_mode','vio') != odometry_mode
            or packet.get('odometry_epoch',0) != odometry_epoch):
        return None
    policy = packet.get('policy', {})
    acquired = packet['acquisition_ns']
    deadline = acquired + min(STALE_NS, packet.get('max_age_ns') or 0)
    if packet.get('manual_reset_epoch') != reset or not policy.get('fresh') or not acquired <= now < deadline:
        return None
    command = policy['command']
    speed, steer, pan = command['speed_m_per_s'], command['steering_rad'], command.get('pan_command')
    if not (0 <= speed <= MAX_SPEED_M_PER_S and abs(steer) <= MAX_STEERING_RAD):
        return None
    if pan is not None and not -1 <= pan <= 1:
        return None
    if odometry_mode != 'off' and not policy.get('motion_valid'):
        speed = steer = 0.
    return speed, steer, pan, deadline


def camera_segment(start, end, projection):
    """Project a floor segment through the exposure's RGB camera and clip at the near plane."""
    transform = projection['base_from_camera']

    def optical(point):
        delta = (point[0]-transform[0][3], point[1]-transform[1][3], -transform[2][3])
        return tuple(sum(transform[j][i]*delta[j] for j in range(3)) for i in range(3))

    a, b = optical(start), optical(end)
    near = .02
    if max(a[2], b[2]) < near:
        return None
    if min(a[2], b[2]) < near:
        fraction = (near-a[2])/(b[2]-a[2])
        clipped = tuple(x+(y-x)*fraction for x,y in zip(a,b))
        if a[2] < near:
            a = clipped
        else:
            b = clipped
    return tuple((projection['cx']+projection['fx']*x/z, projection['cy']+projection['fy']*y/z)
                 for x,y,z in (a,b))


def draw_layers(image, packet, enabled, segment, scale, bounds=None):
    """Draw at the actual presentation resolution. Clip cone overlays to the grid."""
    box = tuple(round(v) for v in bounds) if bounds else (0,0,*image.size)
    if box[2] <= box[0] or box[3] <= box[1]:
        return
    layer = image.crop(box) if bounds else image
    pen = ImageDraw.Draw(layer, 'RGBA')

    def screen(point):
        return point[0]*scale-box[0], point[1]*scale-box[1]

    for key, _, color in LAYERS:
        geometry = packet['policy'].get(key)
        if key not in enabled or not geometry:
            continue
        if key == 'target':
            pair = segment(geometry, geometry)
            if pair:
                x, y = screen(pair[0])
                pen.ellipse((x-6,y-6,x+6,y+6), outline=color, width=2)
                pen.ellipse((x-2,y-2,x+2,y+2), fill=color)
            continue
        pairs = geometry if key in ('edges','gates') else zip(geometry, geometry[1:])
        for a, b in pairs:
            line = segment(a,b)
            if line:
                pen.line([screen(p) for p in line], fill=color+('ae' if key=='edges' else 'ff'),
                         width={'path':3,'edges':1}.get(key,2))
    if bounds:
        image.paste(layer,box)
