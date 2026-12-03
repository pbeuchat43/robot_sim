# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Aspect-preserving driving display with screen-resolution policy overlays."""
import gi
gi.require_version('Gtk', '3.0')
from gi.repository import GdkPixbuf, GLib, Gtk
from PIL import Image

from display_layers import camera_segment, draw_layers


def pixbuf(data, width=640, height=480):
    return GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(data), GdkPixbuf.Colorspace.RGB, False,
                                          8, width, height, 3*width)


class DriveCanvas(Gtk.Image):
    """Fit the source into the allocation without increasing the window's minimum size."""
    def __init__(self, blank):
        super().__init__()
        self.pixels = blank
        self.policy = None
        self.enabled = ()
        self.view = 'camera'
        self.painted_size = None
        self.set_hexpand(True)
        self.set_vexpand(True)
        self.connect('size-allocate', self.resize)
        Gtk.Image.set_from_pixbuf(self, blank)

    def do_get_preferred_width(self):
        return 1, 640

    def do_get_preferred_height(self):
        return 1, 360

    def set_from_pixbuf(self, pixels, *, view='camera', policy=None, layers=()):
        self.pixels, self.view = pixels, view
        self.policy, self.enabled = policy, layers
        self.painted_size = None
        self.paint(self.get_allocated_width(), self.get_allocated_height())

    def get_pixbuf(self):
        return self.pixels

    def resize(self, _, allocation):
        self.paint(allocation.width, allocation.height)

    def paint(self, width, height):
        w, h = self.pixels.get_width(), self.pixels.get_height()
        scale = min(width/w, height/h)
        size = max(1,round(w*scale)), max(1,round(h*scale))
        if size == self.painted_size:
            return
        self.painted_size = size
        if self.view == 'camera' and self.policy and self.enabled:
            def segment(a,b):
                return camera_segment(a,b,self.policy['projection'])
            source = Image.frombytes('RGB', (w,h), self.pixels.get_pixels(), 'raw', 'RGB',
                                     self.pixels.get_rowstride())
            fitted = source.resize(size, Image.Resampling.BILINEAR) if size != source.size else source
            draw_layers(fitted, self.policy, self.enabled, segment, size[0]/w)
            pixels = GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(fitted.tobytes()), GdkPixbuf.Colorspace.RGB,
                                                      False,8,*size,3*size[0])
        elif size != (w,h):
            pixels = self.pixels.scale_simple(*size,GdkPixbuf.InterpType.BILINEAR)
        else:
            pixels = self.pixels
        Gtk.Image.set_from_pixbuf(self,pixels)
