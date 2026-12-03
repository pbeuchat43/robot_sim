#!/usr/bin/python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Local manual-driving window. GTK owns presentation and focus, SDL2 reads standard gamepads."""
import argparse
import json
import math
from pathlib import Path
import secrets
import signal
import sys
import time

import gi
gi.require_version('Gtk', '3.0')
gi.require_version('Gdk', '3.0')
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk
from cone_plot import ConePlot

from drive_canvas import DriveCanvas, pixbuf
from display_layers import CaptureHistory, LAYERS, STALE_NS, current_policy_command
from gamepad import Gamepad
from manual_dynamics import corner_accel_limit
from manual_ipc import CAMERA_HEADER, DEFAULT_GRIP, MAX_SPEED_M_PER_S, MAX_STEERING_RAD, ODOMETRY_MODES, write_json

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'models'))
from camera_profiles import CAMERA_MODELS

VIEWS = ('camera', 'raw', 'filtered')
ALL_VIEWS = (*VIEWS, 'track', 'external')
TITLES = dict(camera='Camera', raw='Raw cones', filtered='Filtered cones', track='Track', external='External')
CONE_ROW_LABELS = {'both': 'Both', 'left': 'Left only', 'right': 'Right only'}
MOTION_KEYS = frozenset(('w', 'Up', 'r', 'a', 'Left', 'd', 'Right', 'q', 'e'))
BRAKE_KEYS = frozenset(('space', 's', 'Down'))
CAMERA_LABELS = {'generic': 'Generic (legacy)', 'd455': 'RealSense D455', 'oak-d-pro-ff': 'OAK-D Pro FF',
                 'oak-d-pro-ff-97': 'OAK-D Pro FF 97°', 'zed-2i': 'ZED 2i'}
WIDTH, HEIGHT = 640, 480
PICKUP_STATUS = {
    'pending': 'Starting pickup', 'brake': 'Stopping before pickup',
    'lift': 'Lifting by the camera tower', 'carry': 'Carrying to track',
    'lower': 'Lowering onto the front wheels', 'settle': 'Settling onto the rear wheels',
}

def read_snapshot(path, view):
    if view in ('camera','external'):
        data = path.read_bytes()
        if len(data) < CAMERA_HEADER.size:
            raise ValueError('incomplete camera header')
        sequence, acquired, width, height = CAMERA_HEADER.unpack_from(data)
        if width < 1 or height < 1 or len(data) != CAMERA_HEADER.size + width*height*3:
            raise ValueError('incomplete camera image')
        return dict(sequence=sequence, acquisition_ns=acquired, width=width, height=height,
                    ready_ns=None, status='ok'), data[CAMERA_HEADER.size:]
    return json.loads(path.read_bytes()), None


def keyboard_command(keys, throttle, steering, brake):
    if keys & BRAKE_KEYS or brake:
        return 0., 0.
    if 'r' in keys:
        throttle = -1.
    elif keys & {'w','Up'}:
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
    camera_restart_pending = False

    def __init__(self, args):
        self.args = args
        self.views = (*VIEWS[:VIEWS.index(args.pipeline)+1], 'track', 'external')
        self.view, self.epoch = args.view, 0
        self.keys = set()
        self.keys_to_release = set()
        self.control = getattr(args, 'control', None)
        self.session_file = None
        self.history = CaptureHistory()
        self.latest_policy = self.policy_file = self.paint_key = None
        self.authority_epoch = self.policy_reset_id = 0
        self.odometry_mode = getattr(args, 'odometry_mode', None) or ('vio' if args.pipeline == 'filtered' else 'off')
        self.odometry_epoch = 0
        self.autonomous = False
        self.pan_target = 0.
        self.immersive = False
        self.switching_course = None
        self.course_request_id = 0
        self.pickup_id = self.pickup_release_ns = 0
        self.pickup_phase = None
        self.course = getattr(args, 'course', 'technical-scaled')
        self.cone_rows = getattr(args, 'cone_rows', 'both')
        self.camera_model = getattr(args, 'camera_model', 'd455')
        self.layers = {}
        self.observer = {}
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
        Gtk.Settings.get_default().set_property('gtk-application-prefer-dark-theme', True)
        self.win = Gtk.Window(title=f'Slash · Driving simulator · {CAMERA_LABELS[self.camera_model]}')
        self.win.set_default_size(1000, 710)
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
        title.set_markup('<b>Slash</b>')
        bar.pack_start(title,True,True,2)
        self.buttons = {}
        group = None
        for view in self.views:
            index = ALL_VIEWS.index(view)
            button = Gtk.RadioButton.new_with_label_from_widget(group, f'{index+1}  {TITLES[view]}')
            group = button
            button.set_mode(False)
            button.set_can_focus(False)
            self.buttons[view] = button
            button.connect('toggled', self.select, view)
            bar.pack_start(button,False,False,0)
        self.buttons[self.view].set_active(True)
        full = self.fullscreen_button = Gtk.Button.new_with_label('Fullscreen')
        full.set_can_focus(False)
        full.set_tooltip_text('Fullscreen (F11). Escape returns to the window.')
        full.connect('clicked', lambda _: self.set_fullscreen(not self.immersive))
        bar.pack_end(full, False, False, 0)
        self.image = DriveCanvas(self.blank)
        outer.pack_start(self.image,True,True,0)
        self.bar = bar
        footer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        outer.pack_start(footer,False,False,0)
        self.footer = footer
        outer = footer
        self.metrics = Gtk.Label(xalign=0)
        self.metrics.set_width_chars(80)
        outer.pack_start(self.metrics,False,False,0)
        options = Gtk.Expander(label='Driving controls and settings')
        options.set_can_focus(False)
        outer.pack_start(options,False,False,0)
        pages = Gtk.Notebook()
        pages.set_name('driving-settings')
        pages.set_can_focus(False)
        options.add(pages)
        driving = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5, border_width=6)
        pages.append_page(driving, Gtk.Label(label='Driving'))
        settings = Gtk.Box(spacing=10)
        driving.pack_start(settings,False,False,0)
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
        actions = Gtk.Box(spacing=8)
        driving.pack_start(actions,False,False,0)
        reset_start = Gtk.Button.new_with_label('Reset to start')
        reset_start.connect('clicked',self.reset,True)
        self.pickup_button = Gtk.Button.new_with_label('Pick up and return to track')
        self.pickup_button.set_tooltip_text('Lift the car by its camera tower and place it facing forward on the nearest centerline.')
        self.pickup_button.connect('clicked', self.request_pickup)
        for widget in (reset_start, self.pickup_button):
            widget.set_can_focus(False)
            actions.pack_start(widget,False,False,0)
        self.pace_grid = Gtk.Grid(column_spacing=10, row_spacing=1)
        driving.pack_start(self.pace_grid,False,False,0)
        self.pace_speed = pace_slider(self.pace_grid, 0, 'Pace max speed', self.max_speed,
                                     lambda value: f'{value:.2f} m/s', 'Link to max speed',
                                     'Link pace speed to manual max speed')
        self.pace_corner = pace_slider(self.pace_grid, 1, 'Pace cornering acceleration', self.grip,
                                      corner_value, 'Link to tire grip',
                                      'Link pace cornering to manual tire grip')
        pace_actions = Gtk.Box(spacing=8)
        driving.pack_start(pace_actions,False,False,0)
        self.reset_pace = Gtk.Button.new_with_label('Reset pace car')
        self.reset_pace.connect('clicked',self.reset,False)
        enable_pace = Gtk.CheckButton.new_with_label('Pace car')
        enable_pace.set_active(self.pace_enabled)
        enable_pace.connect('toggled',self.enable_pace)
        self.marker = Gtk.CheckButton.new_with_label('Show pace car on cone views')
        self.marker.connect('toggled',lambda _: self.redraw_cones())
        for widget in (self.reset_pace,enable_pace,self.marker):
            widget.set_can_focus(False)
            pace_actions.pack_start(widget,False,False,0)
        odometry = Gtk.Box(spacing=6)
        actions.pack_end(odometry,False,False,0)
        odometry.pack_start(Gtk.Label(label='Odometry'),False,False,0)
        modes = Gtk.Box()
        modes.get_style_context().add_class('linked')
        odometry.pack_start(modes,False,False,0)
        self.odometry_buttons = {}
        group = None
        for mode in ODOMETRY_MODES:
            button = Gtk.RadioButton.new_with_label_from_widget(group, 'Off' if mode == 'off' else mode.upper())
            group = button
            button.set_mode(False)
            button.set_can_focus(False)
            if mode == self.odometry_mode:
                button.set_active(True)
            button.connect('toggled', self.change_odometry, mode)
            self.odometry_buttons[mode] = button
            modes.add(button)
        odometry.set_sensitive(args.pipeline == 'filtered')
        odometry.set_tooltip_text('VIO uses stereo and IMU. VO uses stereo. Off uses cone detections without ego-motion compensation.'
                                  if args.pipeline == 'filtered' else 'Odometry and the policy require the filtered pipeline.')
        self.pace_grid.set_sensitive(self.pace_enabled)
        self.reset_pace.set_sensitive(self.pace_enabled)
        self.marker.set_sensitive(self.pace_enabled)
        self.marker.set_no_show_all('raw' not in self.views)
        self.build_controls(bar, pages)
        self.controls = Gtk.Label(xalign=0)
        outer.pack_start(self.controls,False,False,0)
        style = Gtk.CssProvider()
        style.load_from_data(b'''
            window { background: #14212b; color: #e1eaf0; }
            label { color: #dbe6ef; }
            button { background: #223340; color: #dbe6ef; border-color: #40515d; }
            button:checked { background: #275773; color: white; border-color: #4b92bd; }

            #driving-settings { border-color: #40515d; }
            #driving-settings > header { background: #14212b; border-color: #40515d; }
            #driving-settings > stack { background: #1b2c38; color: #dbe6ef; }
            #driving-settings list { background: #14212b; }
            #driving-settings row:selected { background: #275773; }
            #driving-settings check:not(:checked):not(:disabled) { border-color: #8198a8; }
            #driving-settings scale:not(:disabled) trough { background: #6b8293; }
            #driving-settings scale value, #driving-settings scale marks { color: #dbe6ef; }
            #driving-settings scale:disabled value, #driving-settings label:disabled { color: #a9bac7; }
        ''')
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), style, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        self.win.show_all()
        self.win.connect('window-state-event', self.window_state)
        self.win.add_events(Gdk.EventMask.POINTER_MOTION_MASK)
        self.win.connect('motion-notify-event', self.reveal_at_top)
        self.win.get_frame_clock().connect_after('after-paint', self.after_paint)
        self.acknowledge_session()
        self.timer = GLib.timeout_add(6, self.tick)
        print('Manual display ready', flush=True)

    def build_controls(self, bar, pages):
        from tracks import MANUAL_COURSES
        self.auto_button = Gtk.ToggleButton(label='Autonomous')
        self.auto_button.set_can_focus(False)
        self.auto_button.set_sensitive(self.args.pipeline == 'filtered')
        self.auto_button.set_tooltip_text('Let cone_policy drive. Brake to take manual control.')
        self.auto_button.connect('toggled', self.change_authority)
        bar.pack_end(self.auto_button,False,False,0)

        camera = Gtk.Grid(column_spacing=12, row_spacing=4, border_width=6)
        pages.append_page(camera, Gtk.Label(label='Cameras'))
        self.camera_settings = Gtk.Box(spacing=8)
        camera.attach(self.camera_settings, 0,0,2,1)
        self.camera_settings.pack_start(Gtk.Label(label='On-car camera'),False,False,0)
        choices = Gtk.Box()
        choices.get_style_context().add_class('linked')
        self.camera_settings.pack_start(choices,False,False,0)
        self.camera_buttons = {}
        self.start_camera_run = Gtk.Button.new_with_label('Start new run')
        self.start_camera_run.set_tooltip_text('Stop this run and start from the grid with the selected on-car camera.')
        self.start_camera_run.set_can_focus(False)
        self.start_camera_run.set_sensitive(False)
        self.start_camera_run.connect('clicked', self.request_camera_run)
        self.camera_settings.pack_start(self.start_camera_run,False,False,0)
        group = None
        for model in sorted(CAMERA_MODELS, key=lambda name: name == 'generic'):
            button = Gtk.RadioButton.new_with_label_from_widget(group, CAMERA_LABELS[model])
            group = button
            button.set_mode(False)
            button.set_can_focus(False)
            choices.add(button)
            self.camera_buttons[model] = button
            button.connect('toggled', self.select_camera, model)
        self.camera_buttons[self.camera_model].set_active(True)

        def slider(row, label, value, low, high, step, unit):
            adjustment = Gtk.Adjustment(value=value, lower=low, upper=high, step_increment=step,
                                        page_increment=step*5)
            scale = Gtk.Scale(orientation=Gtk.Orientation.HORIZONTAL, adjustment=adjustment)
            scale.set_hexpand(True)
            scale.set_can_focus(False)
            scale.set_digits(0 if step >= 1 else 2)
            scale.set_value_pos(Gtk.PositionType.RIGHT)
            scale.connect('format-value', lambda _, v: f'{v:.0f}°' if unit == '°' else f'{v:.2f} m')
            scale.get_accessible().set_name(label)
            camera.attach(Gtk.Label(label=label, xalign=0),0,row,1,1)
            camera.attach(scale,1,row,1,1)
            return adjustment
        self.pan = slider(1, 'Camera pan (+ left)', 0., -60.,60.,1., '°')
        self.pan_slider = camera.get_child_at(1,1)
        self.observer = {
            'observer_height_m': slider(2, 'External height', 1.1,.12,6.,.05,'m'),
            'observer_forward_m': slider(3, 'External position (+ forward)', -1.8,-8.,3.,.05,'m'),
            'observer_pitch_deg': slider(4, 'External tilt (+ down)', 20.,-45.,89.,1.,'°'),
        }
        reset_view = Gtk.Button.new_with_label('Reset external viewpoint')
        reset_view.set_can_focus(False)
        reset_view.connect('clicked', self.reset_observer)
        camera.attach(reset_view, 1,5,1,1)

        policy = Gtk.FlowBox(column_spacing=10, row_spacing=3, border_width=6)
        policy.set_selection_mode(Gtk.SelectionMode.NONE)
        pages.append_page(policy,Gtk.Label(label='Policy overlays'))
        for key, label, color in LAYERS:
            button = Gtk.CheckButton()
            legend = Gtk.Label()
            legend.set_markup(f'<span foreground="{color}">●</span>  {label}')
            button.add(legend)
            button.get_accessible().set_name(label)
            button.set_can_focus(False)
            button.set_sensitive(self.args.pipeline == 'filtered')
            button.connect('toggled', lambda _: self.refresh(time.monotonic_ns(),redraw=True))
            self.layers[key] = button
            policy.add(button)

        restart = Gtk.Button.new_with_label('Restart policy here')
        restart.set_can_focus(False)
        restart.set_sensitive(self.args.pipeline == 'filtered')
        restart.connect('clicked', self.restart_policy)
        policy.add(restart)

        tracks = Gtk.Box(spacing=8, border_width=6)
        pages.append_page(tracks,Gtk.Label(label='Tracks'))
        self.track_actions = Gtk.Box(spacing=8)
        tracks.pack_start(self.track_actions,False,False,0)
        # A native combo popup takes focus away from the driver and trips brake takeover.
        choices = self.track_choices = Gtk.ListBox()
        choices.set_selection_mode(Gtk.SelectionMode.BROWSE)
        choices.get_accessible().set_name('Track selection')
        self.track_rows = {}
        names = {'technical-scaled':'Expanded technical circuit', 'technical':'Technical circuit',
                 'circuit':'Short circuit', 's-bend':'Open S-bend'}
        for name in MANUAL_COURSES:
            self.add_track_row(name, names[name])
        self.select_course_row(self.course)
        scroll = Gtk.ScrolledWindow()
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroll.set_min_content_height(112)
        scroll.set_min_content_width(210)
        scroll.add(choices)
        self.track_actions.pack_start(scroll,False,False,0)
        rows = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        rows.pack_start(Gtk.Label(label='Cone rows', xalign=0),False,False,0)
        rows.set_tooltip_text('Sides follow the forward direction around the track. Apply with Load track or Random track.')
        self.cone_row_buttons = {}
        group = None
        for value, label in CONE_ROW_LABELS.items():
            button = Gtk.RadioButton.new_with_label_from_widget(group, label)
            group = button
            button.set_can_focus(False)
            rows.pack_start(button,False,False,0)
            self.cone_row_buttons[value] = button
        self.cone_row_buttons[self.cone_rows].set_active(True)
        self.track_actions.pack_start(rows,False,False,0)
        for title, get_name in (('Load track',lambda: choices.get_selected_row().course),
                                ('Random track',lambda: f'random-{secrets.randbits(32)}')):
            button = Gtk.Button.new_with_label(title)
            button.set_can_focus(False)
            button.set_valign(Gtk.Align.CENTER)
            button.connect('clicked', lambda _, select=get_name: self.load_course(select()))
            self.track_actions.pack_start(button,False,False,0)
        self.track_label = Gtk.Label(label=self.loaded_track_label())
        tracks.pack_end(self.track_label,False,False,0)

    def loaded_track_label(self):
        return f'{self.course} · Cone rows: {CONE_ROW_LABELS[self.cone_rows]}'

    def add_track_row(self, name, title):
        row = Gtk.ListBoxRow()
        row.set_can_focus(False)
        row.course = name
        row.add(Gtk.Label(label=title, xalign=0, margin=4))
        self.track_rows[name] = row
        self.track_choices.add(row)
        row.show_all()

    def select_course_row(self, name):
        if name not in self.track_rows:
            self.add_track_row(name, name)
        self.track_choices.select_row(self.track_rows[name])

    def select_camera(self, button, model):
        if button.get_active():
            self.start_camera_run.set_sensitive(model != self.camera_model)

    def release_inputs(self):
        self.keys_to_release.update(self.keys & MOTION_KEYS)
        self.keys.intersection_update(BRAKE_KEYS)
        if self.pad:
            self.pad.armed = False
            self.pad.y_down = True

    def check_handoff_brake(self):
        if not self.autonomous:
            return
        brake = self.pad.sample(self.win.is_active())[2] if self.pad else False
        if brake or self.keys & BRAKE_KEYS:
            self.auto_button.set_active(False)

    def acknowledge_session(self):
        self.pan_target = self.pan.get_value()/60.
        self.send(time.monotonic_ns(), 0., 0.)
        (self.args.ipc/'view-ready').touch()

    def check_session(self):
        if self.control is None:
            return
        path = self.control/'session.json'
        try:
            stat = path.stat()
            identity = stat.st_ino, stat.st_mtime_ns
            if identity == self.session_file:
                return
            session = json.loads(path.read_bytes())
        except FileNotFoundError:
            return
        self.session_file = identity
        ipc, run, model = Path(session['ipc']), Path(session['run']), session['camera_model']
        if not ipc.is_absolute() or not run.is_absolute() or model not in CAMERA_MODELS:
            raise ValueError('invalid manual session descriptor')
        if ipc == self.args.ipc.resolve():
            return
        if not self.camera_restart_pending:
            # Renderer startup retries also receive a fresh IPC directory.
            self.send(time.monotonic_ns(), 0., 0., stop_session=True)
            self.camera_restart_pending = True
        self.check_handoff_brake()
        self.release_inputs()
        self.log.close()
        self.args.ipc, self.args.run, self.args.camera_model = ipc, run, model
        self.args.view, self.camera_model = self.view, model
        self.log = (run/'display.jsonl').open('w', buffering=1)
        self.epoch = self.authority_epoch = self.policy_reset_id = self.odometry_epoch = 0
        self.reset_car_id = self.reset_pace_id = self.reset_requested_ns = 0
        self.pickup_id = self.pickup_release_ns = self.course_request_id = 0
        self.pickup_phase = self.switching_course = None
        self.latest_policy = self.policy_file = self.camera_start = None
        self.saved.clear()
        self.clear_display()
        self.camera_restart_pending = False
        self.win.set_title(f'Slash · Driving simulator · {CAMERA_LABELS[model]}')
        self.camera_buttons[model].set_active(True)
        self.start_camera_run.set_sensitive(False)
        self.win.get_child().set_sensitive(True)
        self.track_actions.set_sensitive(True)
        self.track_label.set_text(self.loaded_track_label())
        self.camera_settings.set_sensitive(True)
        self.pickup_button.set_sensitive(True)
        self.metrics.set_text(f'Waiting for {CAMERA_LABELS[model]}…')
        self.acknowledge_session()

    def request_camera_run(self, _):
        if self.camera_restart_pending or self.switching_course:
            return
        model = next(name for name, button in self.camera_buttons.items() if button.get_active())
        if model == self.camera_model:
            return
        request = dict(camera_model=model, course=self.course, cone_rows=self.cone_rows,
                       odometry_mode=self.odometry_mode, view=self.view, max_speed=self.max_speed.get_value(),
                       grip=self.grip.get_value(), pace_car=self.pace_enabled)
        # Stop both cars before making the restart visible to the supervisor.
        self.release_inputs()
        try:
            self.send(time.monotonic_ns(), 0., 0., stop_session=True)
            self.camera_restart_pending = True
            self.check_handoff_brake()
            self.clear_display()
            self.win.get_child().set_sensitive(False)
            self.metrics.set_text(f'Starting a new run with {CAMERA_LABELS[model]}…')
            write_json(self.args.ipc/'camera-request.json', request)
        except OSError as exc:
            print(f'Could not request a new camera run: {exc}', flush=True)
            self.camera_restart_pending = self.failed = True
            self.win.destroy()

    def load_course(self, name):
        if not name or self.switching_course or self.camera_restart_pending:
            return
        cone_rows = next(rows for rows, button in self.cone_row_buttons.items() if button.get_active())
        self.switching_course = name, cone_rows
        self.course_request_id += 1
        self.track_actions.set_sensitive(False)
        self.camera_settings.set_sensitive(False)
        self.pickup_button.set_sensitive(False)
        self.track_label.set_text('Loading track…')
        self.track_label.set_tooltip_text(f'{name} · Cone rows: {CONE_ROW_LABELS[cone_rows]}')
        self.clear_display()
        self.commands(time.monotonic_ns())
        write_json(self.args.ipc/'course-request.json', dict(course=name, cone_rows=cone_rows, reset_car_id=self.reset_car_id+1,
                                                              request_id=self.course_request_id, pickup_id=self.pickup_id))

    def check_course(self):
        try:
            result = json.loads((self.args.ipc/'course-result.json').read_bytes())
        except FileNotFoundError:
            return
        layout = result['course'], result.get('cone_rows', 'both')
        if (result['request_id'] != self.course_request_id or layout != self.switching_course
                or result['reset_car_id'] != self.reset_car_id+1):
            return
        self.switching_course = None
        self.track_actions.set_sensitive(True)
        self.camera_settings.set_sensitive(True)
        self.pickup_button.set_sensitive(self.pickup_phase is None)
        if result['success']:
            self.course, self.cone_rows = layout
            self.reset_car_id = result['reset_car_id']
            self.reset_requested_ns = result['acquisition_ns']
            self.track_label.set_text(self.loaded_track_label())
            self.track_label.set_tooltip_text(None)
        else:
            self.track_label.set_text(f'Could not load track · {self.loaded_track_label()}')
            self.track_label.set_tooltip_text(result['error'])
        self.select_course_row(self.course)
        self.cone_row_buttons[self.cone_rows].set_active(True)
        self.policy_file = self.latest_policy = None
        self.clear_display()

    def reset_observer(self, _):
        for key, value in (('observer_height_m',1.1),('observer_forward_m',-1.8),('observer_pitch_deg',20.)):
            self.observer[key].set_value(value)

    def set_fullscreen(self, enable):
        self.immersive = enable
        self.chrome(not enable)
        if enable:
            self.win.fullscreen()
        else:
            self.win.unfullscreen()

    def reveal_at_top(self, _, event):
        if self.immersive and event.y < 8 and not self.bar.get_visible():
            self.chrome(True)
        return False

    def chrome(self, visible):
        self.fullscreen_button.set_label('Exit fullscreen' if self.immersive else 'Fullscreen')
        self.bar.set_visible(visible)
        self.footer.set_visible(visible)
        self.win.set_border_width(8 if visible else 0)

    def window_state(self, _, event):
        if event.changed_mask & Gdk.WindowState.FULLSCREEN:
            self.immersive = bool(event.new_window_state & Gdk.WindowState.FULLSCREEN)
            self.chrome(not self.immersive)

    def restart_policy(self, _):
        self.policy_reset_id += 1
        self.latest_policy = None
        self.history.decisions.clear()
        now = time.monotonic_ns()
        self.commands(now)
        self.refresh(now, redraw=True)

    def change_odometry(self, button, mode):
        if button.get_active() and mode != self.odometry_mode:
            self.odometry_mode = mode
            self.odometry_epoch += 1
            self.restart_policy(button)

    def change_authority(self, button):
        self.autonomous = button.get_active()
        self.pan_slider.set_sensitive(not self.autonomous)
        if not self.autonomous:
            self.pan.set_value(self.pan_target*60.)
        self.authority_epoch += 1
        self.keys.intersection_update(BRAKE_KEYS)
        self.send(time.monotonic_ns(),0.,0.)

    def select(self, button, view):
        if button.get_active() and view != self.view:
            self.view, self.epoch = view, self.epoch+1
            self.clear_display()

    def clear_display(self):
        self.last_file = self.last_draw = self.pending = self.snapshot = self.stale = None
        self.history = CaptureHistory()
        self.paint_key = None
        self.draw_times.clear()
        self.last_update_ns = 0
        if hasattr(self, 'image'):
            self.image.set_from_pixbuf(self.blank)

    def redraw_cones(self):
        if self.view != 'camera':
            self.refresh(time.monotonic_ns(),redraw=True)

    def request_pickup(self, _):
        if self.pickup_phase or self.switching_course:
            return
        self.pickup_id += 1
        self.pickup_phase = 'pending'
        self.pickup_button.set_sensitive(False)
        self.commands(time.monotonic_ns())

    def check_pickup(self):
        try:
            pose = json.loads((self.args.ipc/'pose.json').read_bytes())
        except FileNotFoundError:
            return
        if pose.get('pickup_id') != self.pickup_id or pose.get('manual_reset_epoch') != self.reset_car_id:
            return
        self.pickup_phase = pose['pickup_phase']
        if self.pickup_phase is None:
            if self.autonomous and pose['pickup_release_ns'] > self.pickup_release_ns:
                self.pan_target = pose['pan_command']
                self.pan.set_value(60.*self.pan_target)
            self.pickup_release_ns = pose['pickup_release_ns']
            self.pickup_button.set_sensitive(not self.switching_course)

    def reset(self, _, manual):
        now = time.monotonic_ns()
        if manual:
            if self.switching_course:
                return
            self.auto_button.set_active(False)
            self.history = CaptureHistory()
            self.last_file = None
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

    def send(self, now, speed, steer, *, throttle_pressed=False, deadline=0, policy_acquisition_ns=0, stop_session=False):
        if self.camera_restart_pending:
            return
        if self.switching_course or self.pickup_phase:
            speed = steer = 0.
            deadline = 0
        self.speed, self.steer = speed, steer
        self.last_command_ns = now
        accel = corner_accel_limit(self.pace_corner.get_value())
        command = dict(stamp_ns=now, speed_m_per_s=speed, steering_rad=steer, grip=self.grip.get_value(),
                       pace_speed_m_per_s=self.pace_speed.get_value(), pace_enabled=self.pace_enabled and not stop_session,
                       pace_corner_accel_m_per_s2=None if math.isinf(accel) else accel,
                       throttle_pressed=throttle_pressed, reset_car_id=self.reset_car_id, reset_pace_id=self.reset_pace_id)
        command.update(autonomous=self.autonomous and not stop_session, authority_epoch=self.authority_epoch,
                       pickup_id=self.pickup_id, policy_acquisition_ns=policy_acquisition_ns,
                       policy_deadline_ns=deadline, policy_reset_id=self.policy_reset_id, pan_command=self.pan_target,
                       external_view=self.view == 'external', odometry_mode=self.odometry_mode, odometry_epoch=self.odometry_epoch,
                       **{key: adj.get_value() for key, adj in self.observer.items()})
        write_json(self.args.ipc/'command.json', command)

    def on_blur(self, *_):
        self.keys.clear()
        if self.autonomous:
            self.auto_button.set_active(False)
        if self.pad:
            self.pad.armed = False
            self.pad.y_down = True
        if not self.args.demo:
            self.send(time.monotonic_ns(), 0., 0.)
        return False

    def on_key(self, widget, event, down):
        key = Gdk.keyval_name(event.keyval) or ''
        key = key.lower() if len(key) == 1 else key
        if key in self.keys_to_release:
            if not down:
                self.keys_to_release.discard(key)
            return True
        if key in BRAKE_KEYS or (key in MOTION_KEYS and not self.camera_restart_pending):
            if down:
                self.keys.add(key)
                if key in BRAKE_KEYS and self.autonomous:
                    self.auto_button.set_active(False)
            else:
                self.keys.discard(key)
            return True
        if self.camera_restart_pending and key != 'Escape':
            if down and key in MOTION_KEYS:
                self.keys_to_release.add(key)
            return True
        if (key == 'F11' or key == 'Tab' and self.immersive) and down:
            if key not in self.keys:
                if key == 'F11':
                    self.set_fullscreen(not self.immersive)
                elif self.immersive:
                    self.chrome(not self.bar.get_visible())
            self.keys.add(key)
            return True
        if key in ('F11','Tab') and not down and key in self.keys:
            self.keys.discard(key)
            return True
        if key == 'Home' and down:
            self.pan.set_value(0.)
            return True
        if key == 'Escape' and down:
            if self.immersive:
                self.set_fullscreen(False)
            else:
                self.win.destroy()
            return True
        if key in ('1','2','3','4','5') and down:
            view = ALL_VIEWS[int(key)-1]
            if view in self.views:
                self.buttons[view].set_active(True)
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
        pressed = focused and (throttle > 0 or bool(self.keys & {'w','Up','r'}))
        if self.pad and getattr(self.pad, 'reverse_held', False):
            throttle = -throttle
        manual_brake = brake or bool(self.keys & BRAKE_KEYS)
        if self.autonomous and (manual_brake or not focused):
            self.auto_button.set_active(False)
            self.send(now,0.,0.)
            return
        if self.switching_course:
            self.send(now,0.,0.,throttle_pressed=pressed)
            return
        if self.pad and self.pad.cycle_pressed:
            next_view = self.views[(self.views.index(self.view)+1) % len(self.views)]
            self.buttons[next_view].set_active(True)
        if self.autonomous:
            self.read_policy()
            result = current_policy_command(self.latest_policy, now, self.authority_epoch, self.reset_car_id,
                                            self.policy_reset_id, self.odometry_mode, self.odometry_epoch)
            if result is None or self.latest_policy['acquisition_ns'] < self.pickup_release_ns:
                self.send(now,0.,0.)
            else:
                speed, steer, pan, deadline = result
                if pan is not None:
                    self.pan_target = pan
                    self.pan.set_value(60.*pan)
                self.send(now,speed,steer,throttle_pressed=speed>0,deadline=deadline,
                          policy_acquisition_ns=self.latest_policy['acquisition_ns'])
            return
        if focused:
            axis = getattr(self.pad, 'pan_axis', 0.) if self.pad else 0.
            keyboard_pan = int('q' in self.keys) - int('e' in self.keys)
            rate = keyboard_pan or axis
            dt = min(.05, max(0., (now-self.last_command_ns)/1e9))
            if rate:
                self.pan.set_value(self.pan.get_value()+rate*90.*dt)
            self.pan_target = self.pan.get_value()/60.
            throttle, steering = keyboard_command(self.keys,throttle,steering,brake)
        else:
            throttle, steering = 0., 0.
        limit = self.max_speed.get_value()
        self.send(now, throttle*(min(1.,limit) if throttle < 0 else limit),
                  steering*MAX_STEERING_RAD, throttle_pressed=pressed)

    def tick(self):
        if self.closed:
            return False
        try:
            now = time.monotonic_ns()
            self.check_session()
            if self.camera_restart_pending:
                self.check_handoff_brake()
                return True
            if self.switching_course:
                self.check_course()
            if now-self.last_command_ns >= 15_000_000:
                if self.pickup_phase:
                    self.check_pickup()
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

    def read_policy(self):
        if self.args.pipeline != 'filtered':
            return
        path = self.args.ipc/'filtered.json'
        try:
            stat = path.stat()
            key = stat.st_ino, stat.st_mtime_ns
            if key != self.policy_file:
                packet = json.loads(path.read_bytes())
                self.policy_file = key
                self.latest_policy = packet if self.matches_policy_settings(packet) else None
                if 'policy' in packet and self.latest_policy is not None:
                    self.history.add_policy(packet)
        except FileNotFoundError:
            pass

    def matches_policy_settings(self, packet):
        return (packet.get('manual_reset_epoch',0) == self.reset_car_id
                and packet.get('policy_reset_id',0) == self.policy_reset_id
                and packet.get('odometry_mode','vio') == self.odometry_mode
                and packet.get('odometry_epoch',0) == self.odometry_epoch)

    def refresh(self, now, *, redraw=False):
        if self.switching_course:
            return
        self.read_policy()
        view = self.view
        rgb = view in ('camera','external')
        name = 'pose.json' if view == 'track' else view+('.rgb' if rgb else '.json')
        path = self.args.ipc/name
        try:
            stat = path.stat()
            key = stat.st_ino, stat.st_mtime_ns
            if self.last_file != key:
                sample,data = read_snapshot(path,view)
                sample.setdefault('status','ok')
                self.last_file = key
                self.history.add_frame(sample,data)
        except FileNotFoundError:
            pass
        layers = {key for key,button in self.layers.items() if button.get_active()}
        sample,data,match = self.history.display(now, STALE_NS, layers and view in ('camera','raw'))
        if sample is None:
            return
        if view == 'filtered' and 'policy' in sample:
            match = sample
        before_reset = (sample.get('manual_reset_epoch',0) < self.reset_car_id if view in ('raw','filtered')
                        else sample['acquisition_ns'] < self.reset_requested_ns)
        if view == 'filtered' and not self.matches_policy_settings(sample):
            before_reset = True
        stale = now - sample['acquisition_ns'] > STALE_NS or sample['status'] == 'stale' or before_reset
        # A single poll can begin just before a capture is published on another thread.
        self.snapshot = sample
        if (match and (not self.matches_policy_settings(match)
                       or not match.get('policy',{}).get('fresh',False)
                       or now - match['acquisition_ns'] > (match.get('max_age_ns') or 0)
                       or (view == 'camera' and not match.get('projection')))):
            match = None
        identity = (view,sample['sequence'],sample['acquisition_ns'],sample['status'],bool(match),stale)
        if identity == self.paint_key and not redraw:
            return
        self.paint_key = identity
        self.stale = stale
        reference = None
        size = (max(320,self.image.get_allocated_width()), max(220,self.image.get_allocated_height()))
        if view in ('raw','filtered') and self.plot.size != size:
            self.plot = ConePlot(size)
        if stale:
            self.image.set_from_pixbuf(self.plot.draw([], []) if view in ('raw','filtered') else self.blank)
            self.pending = None
            return
        if rgb:
            pixels = pixbuf(data, sample['width'], sample['height'])
        elif view == 'track':
            from tracks import draw_track
            size = max(640,self.image.get_allocated_width()), max(360,self.image.get_allocated_height())
            image = draw_track(self.course,(sample['x_m'],sample['y_m'],sample['yaw_rad']),size,
                               cone_rows=self.cone_rows)
            pixels = pixbuf(image.tobytes(), *image.size)
        else:
            if (self.pace_enabled and self.marker.get_active()
                    and sample.get('pace_reset_epoch',0) >= self.reset_pace_id):
                reference = sample.get('pace_reference')
            pixels = self.plot.draw(sample['points'],sample.get('predicted', []),reference,match,layers)
        self.image.set_from_pixbuf(pixels, view=view, policy=match, layers=layers)
        marker = reference if reference is not None and self.plot.pace_pixel(reference) is not None else None
        self.pending = self.view,self.epoch,sample,pixels,marker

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
        if view in ('raw','filtered'):
            event.update(pace_reference=marker, manual_reset_epoch=sample.get('manual_reset_epoch',0),
                         pace_reset_epoch=sample.get('pace_reset_epoch',0))
        self.log.write(json.dumps(event)+'\n')
        if self.args.demo and view not in self.saved and (view in ('camera','external','track') or sample.get('points')):
            pixels.savev(str(self.args.run/f'display-{view}.png'),'png', [], [])
            self.saved.add(view)

    def update_status(self, now):
        state = 'Loading track…' if self.switching_course else f'Waiting for {CAMERA_LABELS[self.camera_model]}…'
        if self.snapshot:
            age = (now-self.snapshot['acquisition_ns'])/1e6
            hz = ((len(self.draw_times)-1)*1e9/(self.draw_times[-1]-self.draw_times[0])) if len(self.draw_times)>1 else 0.
            status = self.snapshot['status']
            if self.stale:
                text = 'Stale'
            elif self.view == 'filtered' and status in ('initializing','tracking_lost','discontinuous'):
                estimator = self.odometry_mode.upper()
                text = f'Waiting for {estimator}' if status == 'initializing' else f'{estimator} tracking lost'
            else:
                text = status.replace('_',' ')
            state = f'{text}   ·   {age:.0f} ms old   ·   {hz:.1f} Hz'
            if self.view in ('raw','filtered'):
                state += f"   ·   {len(self.snapshot['points']) if not self.stale else 0} cones"
        mode = 'Autonomous' if self.autonomous else 'Manual'
        details = f'{mode}  {self.speed:.2f} m/s  {math.degrees(self.steer):+.1f}°'
        if self.args.pipeline == 'filtered':
            details += '  ·  ' + ('Odometry off' if self.odometry_mode == 'off' else self.odometry_mode.upper())
        packet = self.image.policy if self.image.policy and self.image.enabled else self.latest_policy
        if packet and packet.get('policy') and not self.switching_course and self.matches_policy_settings(packet):
            policy = packet['policy']
            if now-packet['acquisition_ns'] <= min(STALE_NS,packet.get('max_age_ns') or 0) and policy.get('fresh'):
                command = policy['command']
                reason = policy['reason'] if self.odometry_mode == 'off' or policy['motion_valid'] else policy['motion_reason']
                details += (f"   |   Policy  {command['speed_m_per_s']:.2f} m/s"
                            f"  {math.degrees(command['steering_rad']):+.1f}°"
                            f"  ·  {reason.replace('_',' ')}")
            else:
                details += '   |   Waiting for a fresh policy decision'
        self.metrics.set_text(f'{PICKUP_STATUS.get(self.pickup_phase, state)}     |     {details}')
        if self.args.demo:
            helptext = 'Demo · automatic view switching · Esc to close'
        elif self.pad and self.pad.name:
            helptext = f'{self.pad.name} · RT drive · B + RT reverse · LT brake · right stick pan · Y view · F11 fullscreen'
        else:
            helptext = 'W drive · R reverse · A / D steer · Space brake · Q / E pan · Home center · F11 fullscreen · Tab controls'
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
    parser.add_argument('--control',type=Path,help='supervisor directory for changes of renderer session')
    parser.add_argument('--pipeline',required=True,choices=VIEWS)
    parser.add_argument('--view',required=True,choices=ALL_VIEWS)
    parser.add_argument('--course', default='technical-scaled')
    parser.add_argument('--camera-model', choices=CAMERA_MODELS, default='d455')
    parser.add_argument('--cone-rows', choices=CONE_ROW_LABELS, default='both')
    parser.add_argument('--odometry-mode', choices=ODOMETRY_MODES)
    parser.add_argument('--max-speed',type=float,default=MAX_SPEED_M_PER_S)
    parser.add_argument('--grip',type=float,default=DEFAULT_GRIP)
    parser.add_argument('--demo',action='store_true')
    parser.add_argument('--no-pace-car',action='store_true')
    args = parser.parse_args()
    if args.view in VIEWS and VIEWS.index(args.view)>VIEWS.index(args.pipeline):
        parser.error('view must be available in the pipeline')
    if args.pipeline != 'filtered' and args.odometry_mode not in (None, 'off'):
        parser.error('VO and VIO require the filtered pipeline')
    if not 0 <= args.max_speed <= MAX_SPEED_M_PER_S or not 0 <= args.grip <= 1:
        parser.error(f'use a max speed from 0 to {MAX_SPEED_M_PER_S:g} m/s and a grip from 0 to 1')
    if not Gtk.init_check()[0]:
        parser.exit(1,'Cannot open the local GTK display. Run from a terminal in the workstation desktop.\n')
    window = Driver(args)
    for sig in (signal.SIGINT,signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH,sig,lambda: (window.win.destroy(),False)[1])
    Gtk.main()
    return int(getattr(window,'failed',False))


if __name__ == '__main__':
    raise SystemExit(main())
