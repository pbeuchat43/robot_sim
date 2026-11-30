#!/usr/bin/python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Local manual-driving window. GTK owns presentation and focus, SDL2 reads standard gamepads."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

import gi
gi.require_version('Gtk', '3.0')
gi.require_version('Gdk', '3.0')
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk
from PIL import Image, ImageDraw, ImageFont

from gamepad import Gamepad
from manual_ipc import CAMERA_HEADER, write_json

VIEWS = ('camera', 'raw', 'filtered')
TITLES = {'camera':'Camera', 'raw':'Raw cones', 'filtered':'Filtered cones'}
WIDTH, HEIGHT = 640, 480
STALE_NS = 250_000_000
SKY = '#101b23'
INK = '#dce7ec'
GRID = '#30414e'
MUTED = '#8da5b3'
CONE = '#53bbff'
PALE = '#f0bc70'
FONT = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)


def pixbuf(data):
    return GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(data), GdkPixbuf.Colorspace.RGB, False,
                                          8, WIDTH, HEIGHT, 3*WIDTH)


class ConePlot:
    """Same vehicle-centric scale for both data sources; one metre per grid square."""
    scale, cx, cy = 68, 320, 433

    def __init__(self):
        self.background = Image.new('RGB', (WIDTH, HEIGHT), SKY)
        pen = ImageDraw.Draw(self.background)
        for y in range(-4, 5):
            u = self.cx - y*self.scale
            pen.line((u, 23, u, self.cy), fill=GRID)
            if y:
                pen.text((u,self.cy+8), f'{abs(y)}', fill=MUTED, font=FONT, anchor='mt')
        for x in range(7):
            v = self.cy - x*self.scale
            pen.line((30,v,610,v), fill=GRID)
            pen.text((16,v), str(x), fill=MUTED, anchor='mm', font=FONT)
        pen.text((37,8), 'Forward (m)', fill=INK, font=FONT)
        pen.text((self.cx,463),'←  Left     ·     Right  →     (m)', anchor='mt', fill=MUTED, font=FONT)
        pen.polygon([(self.cx,self.cy-12),(self.cx-9,self.cy+8),(self.cx+9,self.cy+8)], fill=PALE)

    def draw(self, points, predicted):
        image = self.background.copy()
        pen = ImageDraw.Draw(image)
        for idx, (x,y) in enumerate(points):
            u, v = self.cx-y*self.scale, self.cy-x*self.scale
            if 30 <= u <= 610 and 23 <= v <= self.cy:
                retained = idx < len(predicted) and predicted[idx]
                pen.ellipse((u-5,v-5,u+5,v+5), outline=CONE, fill=None if retained else CONE, width=2)
        return pixbuf(image.tobytes())


def read_snapshot(path, view):
    if view == 'camera':
        data = path.read_bytes()
        if len(data) != CAMERA_HEADER.size + WIDTH*HEIGHT*3:
            raise ValueError('incomplete camera image')
        sequence, acquired = CAMERA_HEADER.unpack_from(data)
        return {'sequence':sequence, 'acquisition_ns':acquired, 'ready_ns':None, 'status':'ok'}, data[CAMERA_HEADER.size:]
    return json.loads(path.read_bytes()), None


def keyboard_command(keys, throttle, steering, brake):
    if 'space' in keys or keys & {'s','Down'} or brake:
        return 0., 0.
    if keys & {'w','Up'}:
        throttle = 1.
    left, right = bool(keys & {'a','Left'}), bool(keys & {'d','Right'})
    if left or right:
        steering = float(left) - float(right)
    return throttle, steering


class Driver:
    def __init__(self, args):
        self.args = args
        self.views = VIEWS[:VIEWS.index(args.pipeline)+1]
        self.view, self.epoch = args.view, 0
        self.keys = set()
        self.closed = False
        self.camera_start = None
        self.last_file = self.last_draw = self.pending = self.snapshot = None
        self.last_update_ns = self.last_command_ns = 0
        self.draw_times = []
        self.speed = self.steer = 0.
        self.stale = None
        self.saved = set()
        self.log = (args.run/'display.jsonl').open('w', buffering=1)
        self.plot = ConePlot()
        self.blank = pixbuf(bytes(WIDTH*HEIGHT*3))
        self.pad = None
        self.pad_error = ''
        try:
            self.pad = Gamepad()
        except OSError as exc:
            self.pad_error = str(exc)
            print(f'Gamepad unavailable, keyboard ready: {exc}', flush=True)
        self.win = Gtk.Window(title='Slash · Manual drive')
        self.win.set_resizable(False)
        self.win.set_border_width(12)
        self.win.set_position(Gtk.WindowPosition.CENTER)
        self.win.connect('destroy', self.close)
        self.win.connect('key-press-event', self.on_key, True)
        self.win.connect('key-release-event', self.on_key, False)
        self.win.connect('focus-out-event', self.on_blur)
        outer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=9)
        self.win.add(outer)
        bar = Gtk.Box(spacing=6)
        outer.pack_start(bar,False,False,0)
        title = Gtk.Label(xalign=0)
        title.set_markup('<b>Slash</b>  /  Manual drive')
        bar.pack_start(title,True,True,2)
        self.buttons = {}
        group = None
        for index, view in enumerate(self.views):
            button = Gtk.RadioButton.new_with_label_from_widget(group, f'{index+1}  {TITLES[view]}')
            group = button
            button.set_mode(False)
            button.set_can_focus(False)
            self.buttons[view] = button
            button.connect('toggled', self.select, view)
            bar.pack_start(button,False,False,0)
        self.buttons[self.view].set_active(True)
        self.image = Gtk.Image.new_from_pixbuf(self.blank)
        outer.pack_start(self.image,False,False,0)
        self.metrics = Gtk.Label(xalign=0)
        self.metrics.set_width_chars(80)
        outer.pack_start(self.metrics,False,False,0)
        self.controls = Gtk.Label(xalign=0)
        outer.pack_start(self.controls,False,False,0)
        style = Gtk.CssProvider()
        style.load_from_data(b'window {background:#14212b;color:#e1eaf0} label {color:#dbe6ef} '
                             b'button {background:#223340;color:#dbe6ef;border-color:#40515d} '
                             b'button:checked {background:#275773;color:white;border-color:#4b92bd}')
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), style, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        self.win.show_all()
        self.win.get_frame_clock().connect_after('after-paint', self.after_paint)
        self.timer = GLib.timeout_add(6, self.tick)
        print('Manual display ready', flush=True)

    def select(self, button, view):
        if button.get_active() and view != self.view:
            self.view, self.epoch = view, self.epoch+1
            self.last_file = self.last_draw = self.pending = self.snapshot = self.stale = None
            self.draw_times.clear()
            self.last_update_ns = 0
            if hasattr(self, 'image'):
                self.image.set_from_pixbuf(self.blank)

    def send(self, now, speed, steer):
        self.speed, self.steer = speed, steer
        self.last_command_ns = now
        write_json(self.args.ipc/'command.json', {'stamp_ns':now,'speed_m_s':speed,'steering_rad':steer})

    def on_blur(self, *_):
        self.keys.clear()
        if self.pad:
            self.pad.armed = False
            self.pad.y_down = True
        if not self.args.demo:
            self.send(time.monotonic_ns(), 0., 0.)
        return False

    def on_key(self, widget, event, down):
        key = Gdk.keyval_name(event.keyval) or ''
        key = key.lower() if len(key) == 1 else key
        if key == 'Escape' and down:
            self.win.destroy()
            return True
        if key in ('1','2','3') and down:
            view = VIEWS[int(key)-1]
            if view in self.views:
                self.buttons[view].set_active(True)
            return True
        if key in ('w','a','s','d','Up','Left','Down','Right','space'):
            if down:
                self.keys.add(key)
            else:
                self.keys.discard(key)
            return True
        return False

    def commands(self, now):
        if self.args.demo:
            if self.camera_start is None and (self.args.ipc/'camera.rgb').exists():
                self.camera_start = now
            if self.camera_start is None:
                self.send(now,0.,0.)
                return
            elapsed = (now-self.camera_start)/1e9
            selected = (self.views.index(self.args.view)+int(elapsed//3)) % len(self.views)
            self.buttons[self.views[selected]].set_active(True)
            # Move gently on the start straight without feeding a surveyed pose to perception.
            self.send(now,min(.18,self.args.max_speed), .035*math.sin(elapsed*2))
            return
        focused = self.win.is_active()
        throttle, steering, brake = self.pad.sample(focused) if self.pad else (0.,0.,False)
        if self.pad and self.pad.cycle_pressed:
            next_view = self.views[(self.views.index(self.view)+1) % len(self.views)]
            self.buttons[next_view].set_active(True)
        if focused:
            throttle, steering = keyboard_command(self.keys,throttle,steering,brake)
        else:
            throttle, steering = 0., 0.
        self.send(now, throttle*self.args.max_speed, steering*.45)

    def tick(self):
        if self.closed:
            return False
        try:
            now = time.monotonic_ns()
            if now-self.last_command_ns >= 15_000_000:
                self.commands(now)
            self.refresh(now)
            if now-self.last_update_ns >= 125_000_000:
                self.update_status(now)
                self.last_update_ns = now
        except Exception as exc:
            # A GLib callback exception otherwise silently stops the UI's timers.
            print(f'Manual display failed: {exc!r}', flush=True)
            self.failed = True
            self.win.destroy()
            return False
        return True

    def refresh(self, now):
        path = self.args.ipc/('camera.rgb' if self.view=='camera' else self.view+'.json')
        image_bytes = None
        changed = False
        try:
            stat = path.stat()
            key = stat.st_ino,stat.st_mtime_ns
            if self.last_file != key:
                sample,image_bytes = read_snapshot(path,self.view)
                self.last_file = key
                changed = self.snapshot is None or self.snapshot['sequence'] != sample['sequence'] or self.snapshot['status'] != sample['status']
                self.snapshot = sample
        except FileNotFoundError:
            pass
        if self.snapshot is None:
            return
        age = now-self.snapshot['acquisition_ns']
        stale = age > STALE_NS or self.snapshot['status'] == 'stale'
        if stale and self.stale != stale:
            self.image.set_from_pixbuf(self.blank if self.view=='camera' else self.plot.draw([], []))
            self.pending = None
        if changed and not stale:
            if self.view == 'camera':
                pixels = pixbuf(image_bytes)
            else:
                pixels = self.plot.draw(self.snapshot['points'],self.snapshot.get('predicted', []))
            self.image.set_from_pixbuf(pixels)
            self.pending = self.view,self.epoch,self.snapshot,pixels
        self.stale = stale

    def after_paint(self, clock):
        if self.pending is None:
            return
        view,epoch,sample,pixels = self.pending
        self.pending = None
        identity = view,sample['sequence']
        if self.last_draw == identity:
            return
        self.last_draw = identity
        now = time.monotonic_ns()
        self.draw_times = (self.draw_times + [now])[-31:]
        self.log.write(json.dumps({'view':view,'view_epoch':epoch,'sequence':sample['sequence'],
                                   'acquisition_ns':sample['acquisition_ns'],'ready_ns':sample.get('ready_ns'),
                                   'drawn_ns':now,'status':sample['status'], 'points':len(sample.get('points', []))})+'\n')
        if self.args.demo and view not in self.saved and (view=='camera' or sample.get('points')):
            pixels.savev(str(self.args.run/f'display-{view}.png'),'png', [], [])
            self.saved.add(view)

    def update_status(self, now):
        state = 'Waiting for sensor'
        if self.snapshot:
            age = (now-self.snapshot['acquisition_ns'])/1e6
            hz = ((len(self.draw_times)-1)*1e9/(self.draw_times[-1]-self.draw_times[0])) if len(self.draw_times)>1 else 0.
            text = 'Stale' if self.stale else self.snapshot['status'].replace('_',' ')
            state = f'{text}   ·   {age:.0f} ms old   ·   {hz:.1f} Hz'
            if self.view != 'camera':
                state += f"   ·   {len(self.snapshot['points']) if not self.stale else 0} cones"
        self.metrics.set_text(f'{state}     |     Command  {self.speed:.2f} m/s   {math.degrees(self.steer):+.0f}°')
        if self.args.demo:
            helptext = 'Demo input · automatic view switching · Esc to close'
        elif self.pad and self.pad.name:
            helptext = f'{self.pad.name} · left stick steers · RT throttle · LT brake · Y next view · Esc close'
        else:
            helptext = 'Keyboard · W / ↑ throttle, A D / ← → steer, Space or S / ↓ brake · Esc to close'
        if self.view == 'filtered':
            helptext += '   |   Hollow = predicted'
        self.controls.set_text(helptext)

    def close(self, *_):
        if self.closed:
            return
        self.closed = True
        try:
            self.send(time.monotonic_ns(),0.,0.)
        finally:
            if self.pad:
                self.pad.close()
            self.log.close()
            Gtk.main_quit()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ipc',required=True,type=Path)
    parser.add_argument('--run',required=True,type=Path)
    parser.add_argument('--pipeline',required=True,choices=VIEWS)
    parser.add_argument('--view',required=True,choices=VIEWS)
    parser.add_argument('--max-speed',type=float,default=1.)
    parser.add_argument('--demo',action='store_true')
    args = parser.parse_args()
    if VIEWS.index(args.view)>VIEWS.index(args.pipeline) or not 0 < args.max_speed <= 2.5:
        parser.error('view must be available in the pipeline and speed must be in (0, 2.5] m/s')
    if not Gtk.init_check()[0]:
        parser.exit(1,'Cannot open the local GTK display. Run from a terminal in the workstation desktop.\n')
    window = Driver(args)
    for sig in (signal.SIGINT,signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH,sig,lambda: (window.win.destroy(),False)[1])
    Gtk.main()
    return int(getattr(window,'failed',False))


if __name__ == '__main__':
    raise SystemExit(main())
