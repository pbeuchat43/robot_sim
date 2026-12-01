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
from manual_dynamics import corner_accel_limit
from manual_ipc import CAMERA_HEADER, DEFAULT_GRIP, MAX_SPEED_M_PER_S, MAX_STEERING_RAD, write_json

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
PACE = '#ff9248'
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

    def pace_pixel(self, reference):
        x,y = reference['xy']
        u,v = self.cx-y*self.scale, self.cy-x*self.scale
        return (u,v) if 30 <= u <= 610 and 23 <= v <= self.cy else None

    def draw(self, points, predicted, pace_reference=None):
        image = self.background.copy()
        pen = ImageDraw.Draw(image)
        for idx, (x,y) in enumerate(points):
            u, v = self.cx-y*self.scale, self.cy-x*self.scale
            if 30 <= u <= 610 and 23 <= v <= self.cy:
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
            pen.text((609,8),label,fill=PACE,font=FONT,anchor='rt')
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


def corner_value(grip):
    accel = corner_accel_limit(grip)
    return 'Unlimited' if math.isinf(accel) else f'{accel:.2f} m/s²'


def pace_slider(grid, row, label, source, format_value, link_label, link_name):
    """A checked link mirrors one manual setting. Unlinking leaves its current value in place."""
    adjustment = Gtk.Adjustment(value=source.get_value(), lower=source.get_lower(), upper=source.get_upper(),
                                step_increment=source.get_step_increment(), page_increment=source.get_page_increment())
    grid.attach(Gtk.Label(label=label, xalign=0),0,row,1,1)
    scale = Gtk.Scale(orientation=Gtk.Orientation.HORIZONTAL, adjustment=adjustment)
    scale.set_hexpand(True)
    scale.set_can_focus(False)
    scale.set_digits(2)
    scale.set_value_pos(Gtk.PositionType.RIGHT)
    scale.connect('format-value', lambda _, value: format_value(value))
    scale.get_accessible().set_name(label)
    grid.attach(scale,1,row,1,1)
    link = Gtk.CheckButton.new_with_label(link_label)
    link.set_can_focus(False)
    link.get_accessible().set_name(link_name)
    grid.attach(link,2,row,1,1)

    def sync(*_):
        linked = link.get_active()
        scale.set_sensitive(not linked)
        if linked:
            adjustment.set_value(source.get_value())

    source.connect('value-changed', sync)
    link.connect('toggled', sync)
    link.set_active(True)
    return adjustment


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
        self.reset_car_id = self.reset_pace_id = self.reset_requested_ns = 0
        self.pace_enabled = not args.no_pace_car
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
        self.win.set_border_width(8)
        self.win.set_position(Gtk.WindowPosition.CENTER)
        self.win.connect('destroy', self.close)
        self.win.connect('key-press-event', self.on_key, True)
        self.win.connect('key-release-event', self.on_key, False)
        self.win.connect('focus-out-event', self.on_blur)
        outer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=3)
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
        settings = Gtk.Box(spacing=10)
        outer.pack_start(settings,False,False,0)
        settings.pack_start(Gtk.Label(label='Tire grip'),False,False,0)
        self.grip = Gtk.Adjustment(value=args.grip, lower=0., upper=1., step_increment=.01, page_increment=.1)
        scale = Gtk.Scale(orientation=Gtk.Orientation.HORIZONTAL, adjustment=self.grip)
        scale.set_digits(2)
        scale.set_value_pos(Gtk.PositionType.RIGHT)
        scale.connect('format-value', lambda _, value: f'{value:.0%} · {corner_value(value)}')
        scale.set_tooltip_text('Estimated cornering acceleration at the onset of rear tire slip on level ground '
                               'with steady steering and no braking. Kinematic grip has no slip limit.')
        scale.add_mark(0., Gtk.PositionType.BOTTOM, 'Slippery')
        scale.add_mark(1., Gtk.PositionType.BOTTOM, 'Kinematic')
        scale.set_can_focus(False)  # Steering keys stay assigned to the car when dragging the slider.
        scale.get_accessible().set_name('Tire grip')
        settings.pack_start(scale,True,True,0)
        settings.pack_start(Gtk.Label(label='Max speed'),False,False,0)
        self.max_speed = Gtk.Adjustment(value=args.max_speed, lower=0., upper=MAX_SPEED_M_PER_S,
                                        step_increment=.1, page_increment=.5)
        speed_scale = Gtk.Scale(orientation=Gtk.Orientation.HORIZONTAL, adjustment=self.max_speed)
        speed_scale.set_digits(2)
        speed_scale.set_value_pos(Gtk.PositionType.RIGHT)
        speed_scale.connect('format-value', lambda _, value: f'{value:.2f} m/s')
        speed_scale.set_can_focus(False)
        speed_scale.get_accessible().set_name('Max speed')
        settings.pack_start(speed_scale,True,True,0)
        self.pace_grid = Gtk.Grid(column_spacing=10, row_spacing=1)
        outer.pack_start(self.pace_grid,False,False,0)
        self.pace_speed = pace_slider(self.pace_grid, 0, 'Pace max speed', self.max_speed,
                                     lambda value: f'{value:.2f} m/s', 'Link to max speed',
                                     'Link pace speed to manual max speed')
        self.pace_corner = pace_slider(self.pace_grid, 1, 'Pace cornering acceleration', self.grip,
                                      corner_value, 'Link to tire grip',
                                      'Link pace cornering to manual tire grip')
        actions = Gtk.Box(spacing=8)
        outer.pack_start(actions,False,False,0)
        reset_start = Gtk.Button.new_with_label('Reset to start')
        reset_start.connect('clicked',self.reset,True)
        self.reset_pace = Gtk.Button.new_with_label('Reset pace car')
        self.reset_pace.connect('clicked',self.reset,False)
        enable_pace = Gtk.CheckButton.new_with_label('Pace car')
        enable_pace.set_active(self.pace_enabled)
        enable_pace.connect('toggled',self.enable_pace)
        self.marker = Gtk.CheckButton.new_with_label('Show pace car on cone views')
        self.marker.connect('toggled',lambda _: self.redraw_cones())
        for widget in (reset_start,self.reset_pace,enable_pace,self.marker):
            widget.set_can_focus(False)
            actions.pack_start(widget,False,False,0)
        self.pace_grid.set_sensitive(self.pace_enabled)
        self.reset_pace.set_sensitive(self.pace_enabled)
        self.marker.set_sensitive(self.pace_enabled)
        self.marker.set_no_show_all('raw' not in self.views)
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

    def redraw_cones(self):
        if self.view != 'camera':
            self.refresh(time.monotonic_ns(),redraw=True)

    def reset(self, _, manual):
        now = time.monotonic_ns()
        if manual:
            self.reset_car_id += 1
            self.reset_requested_ns = now
        else:
            self.reset_pace_id += 1
        self.commands(now)
        self.refresh(now,redraw=True)

    def enable_pace(self, widget):
        self.pace_enabled = widget.get_active()
        if self.pace_enabled:
            self.reset_pace_id += 1
        for w in (self.reset_pace,self.pace_grid,self.marker):
            w.set_sensitive(self.pace_enabled)
        self.commands(time.monotonic_ns())
        self.redraw_cones()

    def send(self, now, speed, steer, *, throttle_pressed=False):
        self.speed, self.steer = speed, steer
        self.last_command_ns = now
        accel = corner_accel_limit(self.pace_corner.get_value())
        command = dict(stamp_ns=now, speed_m_per_s=speed, steering_rad=steer, grip=self.grip.get_value(),
                       pace_speed_m_per_s=self.pace_speed.get_value(), pace_enabled=self.pace_enabled,
                       pace_corner_accel_m_per_s2=None if math.isinf(accel) else accel,
                       throttle_pressed=throttle_pressed, reset_car_id=self.reset_car_id, reset_pace_id=self.reset_pace_id)
        write_json(self.args.ipc/'command.json', command)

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
            self.send(now,min(.18,self.max_speed.get_value()), .035*math.sin(elapsed*2),throttle_pressed=True)
            return
        focused = self.win.is_active()
        throttle, steering, brake = self.pad.sample(focused) if self.pad else (0.,0.,False)
        pressed = focused and (throttle > 0 or bool(self.keys & {'w','Up'}))
        if self.pad and self.pad.cycle_pressed:
            next_view = self.views[(self.views.index(self.view)+1) % len(self.views)]
            self.buttons[next_view].set_active(True)
        if focused:
            throttle, steering = keyboard_command(self.keys,throttle,steering,brake)
        else:
            throttle, steering = 0., 0.
        self.send(now, throttle*self.max_speed.get_value(), steering*MAX_STEERING_RAD, throttle_pressed=pressed)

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

    def refresh(self, now, *, redraw=False):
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
        before_reset = (self.snapshot['acquisition_ns'] < self.reset_requested_ns if self.view == 'camera'
                        else self.snapshot.get('manual_reset_epoch',0) < self.reset_car_id)
        stale = age > STALE_NS or self.snapshot['status'] == 'stale' or before_reset
        if stale and self.stale != stale:
            self.image.set_from_pixbuf(self.blank if self.view=='camera' else self.plot.draw([], []))
            self.pending = None
        if not stale and (changed or (redraw and self.view != 'camera')):
            reference = None
            if self.view == 'camera':
                pixels = pixbuf(image_bytes)
            else:
                if (self.pace_enabled and self.marker.get_active()
                        and self.snapshot.get('pace_reset_epoch',0) >= self.reset_pace_id):
                    reference = self.snapshot.get('pace_reference')
                pixels = self.plot.draw(self.snapshot['points'],self.snapshot.get('predicted', []),reference)
            self.image.set_from_pixbuf(pixels)
            marker = reference if reference is not None and self.plot.pace_pixel(reference) is not None else None
            self.pending = self.view,self.epoch,self.snapshot,pixels,marker
        self.stale = stale

    def after_paint(self, clock):
        if self.pending is None:
            return
        view,epoch,sample,pixels,marker = self.pending
        self.pending = None
        identity = view,sample['sequence']
        if self.last_draw == identity:
            return
        self.last_draw = identity
        now = time.monotonic_ns()
        self.draw_times = (self.draw_times + [now])[-31:]
        event = dict(view=view, view_epoch=epoch, sequence=sample['sequence'], acquisition_ns=sample['acquisition_ns'],
                     ready_ns=sample.get('ready_ns'), drawn_ns=now, status=sample['status'], points=len(sample.get('points', [])))
        if view != 'camera':
            event.update(pace_reference=marker, manual_reset_epoch=sample.get('manual_reset_epoch',0),
                         pace_reset_epoch=sample.get('pace_reset_epoch',0))
        self.log.write(json.dumps(event)+'\n')
        if self.args.demo and view not in self.saved and (view=='camera' or sample.get('points')):
            pixels.savev(str(self.args.run/f'display-{view}.png'),'png', [], [])
            self.saved.add(view)

    def update_status(self, now):
        state = 'Waiting for sensor'
        if self.snapshot:
            age = (now-self.snapshot['acquisition_ns'])/1e6
            hz = ((len(self.draw_times)-1)*1e9/(self.draw_times[-1]-self.draw_times[0])) if len(self.draw_times)>1 else 0.
            status = self.snapshot['status']
            if self.stale:
                text = 'Stale'
            elif self.view == 'filtered' and status in ('initializing','tracking_lost','discontinuous'):
                text = 'Waiting for VIO' if status == 'initializing' else 'VIO tracking lost'
            else:
                text = status.replace('_',' ')
            state = f'{text}   ·   {age:.0f} ms old   ·   {hz:.1f} Hz'
            if self.view != 'camera':
                state += f"   ·   {len(self.snapshot['points']) if not self.stale else 0} cones"
        self.metrics.set_text(f'{state}     |     Command  {self.speed:.2f} m/s   {math.degrees(self.steer):+.1f}°')
        if self.args.demo:
            helptext = 'Demo input · automatic view switching · Esc to close'
        elif self.pad and self.pad.name:
            helptext = f'{self.pad.name} · left stick steers · RT throttle · LT brake · Y next view · Esc close'
        else:
            helptext = 'Keyboard · W / ↑ throttle, A D / ← → steer, Space or S / ↓ brake · Esc to close'
        if self.view == 'filtered':
            if self.snapshot and self.snapshot['status'] in ('tracking_lost','discontinuous','initializing'):
                helptext += '   |   2 for raw cones'
            else:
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
    parser.add_argument('--max-speed',type=float,default=MAX_SPEED_M_PER_S)
    parser.add_argument('--grip',type=float,default=DEFAULT_GRIP)
    parser.add_argument('--demo',action='store_true')
    parser.add_argument('--no-pace-car',action='store_true')
    args = parser.parse_args()
    if VIEWS.index(args.view)>VIEWS.index(args.pipeline):
        parser.error('view must be available in the pipeline')
    if not 0 < args.max_speed <= MAX_SPEED_M_PER_S or not 0 <= args.grip <= 1:
        parser.error(f'use a positive max speed up to {MAX_SPEED_M_PER_S:g} m/s and a grip from 0 to 1')
    if not Gtk.init_check()[0]:
        parser.exit(1,'Cannot open the local GTK display. Run from a terminal in the workstation desktop.\n')
    window = Driver(args)
    for sig in (signal.SIGINT,signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH,sig,lambda: (window.win.destroy(),False)[1])
    Gtk.main()
    return int(getattr(window,'failed',False))


if __name__ == '__main__':
    raise SystemExit(main())
