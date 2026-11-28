#!/usr/bin/env python3
#
# The MIT License (MIT)
# Copyright © 2026 DAB-Embedded BV
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the “Software”), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
#
"""
v4l2_viewer.py - USB (UVC / V4L2) camera viewer with a live control panel.

Features
  * Reads everything directly from the V4L2 device via ioctl():
      - device capabilities (driver, card name, bus)
      - all pixel formats, frame sizes and frame rates (video modes)
      - all controls (type, range, step, default, menu items, flags)
  * Shows live video, with a panel on the right containing:
      - video-mode selector (format / resolution / fps)
      - every camera control: integer controls as sliders (+ spin box),
        booleans as check boxes, menus as drop-downs, buttons as buttons
      - per-control "reset to default" and a global "Reset all"
      - JPEG snapshot button (full-resolution frame, also bound to Space)
  * Controls that become inactive (e.g. Exposure while Auto-Exposure is on)
    are greyed out automatically; values are re-read once per second so
    auto-adjusted values (auto exposure / auto white balance) stay current.

Requirements (Linux):
    pip install opencv-python-headless numpy PyQt5      # or PySide6
  (use opencv-python-HEADLESS: the regular opencv-python wheel ships its own
   Qt plugins which clash with PyQt5/PySide6)

Usage:
    python3 v4l2_viewer.py                      # /dev/video0, best mode
    python3 v4l2_viewer.py -d /dev/video2
    python3 v4l2_viewer.py --fourcc MJPG --width 1920 --height 1080 --fps 60
    python3 v4l2_viewer.py --list               # print all V4L2 info and exit
    python3 v4l2_viewer.py -o ~/Pictures -q 95  # snapshot folder / JPEG quality
"""

import argparse
import ctypes
import errno
import fcntl
import os
import sys
import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

try:
    from PyQt5 import QtCore, QtGui, QtWidgets
    Signal = QtCore.pyqtSignal
except ImportError:  # fall back to PySide6
    from PySide6 import QtCore, QtGui, QtWidgets
    Signal = QtCore.Signal


# =============================================================================
#  Low-level V4L2 bindings (ctypes + ioctl)
# =============================================================================

_IOC_WRITE, _IOC_READ = 1, 2


def _IOC(direction, type_char, nr, size):
    return (direction << 30) | (size << 16) | (ord(type_char) << 8) | nr


def _IOR(t, nr, struct):
    return _IOC(_IOC_READ, t, nr, ctypes.sizeof(struct))


def _IOWR(t, nr, struct):
    return _IOC(_IOC_READ | _IOC_WRITE, t, nr, ctypes.sizeof(struct))


u8, u32, s32, s64 = ctypes.c_uint8, ctypes.c_uint32, ctypes.c_int32, ctypes.c_int64


class v4l2_capability(ctypes.Structure):
    _fields_ = [("driver", u8 * 16), ("card", u8 * 32), ("bus_info", u8 * 32),
                ("version", u32), ("capabilities", u32), ("device_caps", u32),
                ("reserved", u32 * 3)]


class v4l2_fmtdesc(ctypes.Structure):
    _fields_ = [("index", u32), ("type", u32), ("flags", u32),
                ("description", u8 * 32), ("pixelformat", u32),
                ("mbus_code", u32), ("reserved", u32 * 3)]


class v4l2_frmsize_discrete(ctypes.Structure):
    _fields_ = [("width", u32), ("height", u32)]


class v4l2_frmsize_stepwise(ctypes.Structure):
    _fields_ = [("min_width", u32), ("max_width", u32), ("step_width", u32),
                ("min_height", u32), ("max_height", u32), ("step_height", u32)]


class _frmsize_union(ctypes.Union):
    _fields_ = [("discrete", v4l2_frmsize_discrete),
                ("stepwise", v4l2_frmsize_stepwise)]


class v4l2_frmsizeenum(ctypes.Structure):
    _fields_ = [("index", u32), ("pixel_format", u32), ("type", u32),
                ("u", _frmsize_union), ("reserved", u32 * 2)]


class v4l2_fract(ctypes.Structure):
    _fields_ = [("numerator", u32), ("denominator", u32)]


class v4l2_frmival_stepwise(ctypes.Structure):
    _fields_ = [("min", v4l2_fract), ("max", v4l2_fract), ("step", v4l2_fract)]


class _frmival_union(ctypes.Union):
    _fields_ = [("discrete", v4l2_fract), ("stepwise", v4l2_frmival_stepwise)]


class v4l2_frmivalenum(ctypes.Structure):
    _fields_ = [("index", u32), ("pixel_format", u32), ("width", u32),
                ("height", u32), ("type", u32), ("u", _frmival_union),
                ("reserved", u32 * 2)]


class v4l2_queryctrl(ctypes.Structure):
    _fields_ = [("id", u32), ("type", u32), ("name", u8 * 32),
                ("minimum", s32), ("maximum", s32), ("step", s32),
                ("default_value", s32), ("flags", u32), ("reserved", u32 * 2)]


class _querymenu_union(ctypes.Union):
    _pack_ = 1
    _fields_ = [("name", u8 * 32), ("value", s64)]


class v4l2_querymenu(ctypes.Structure):
    _pack_ = 1  # the kernel struct is __attribute__((packed))
    _fields_ = [("id", u32), ("index", u32), ("u", _querymenu_union),
                ("reserved", u32)]


class v4l2_control(ctypes.Structure):
    _fields_ = [("id", u32), ("value", s32)]


VIDIOC_QUERYCAP = _IOR("V", 0, v4l2_capability)
VIDIOC_ENUM_FMT = _IOWR("V", 2, v4l2_fmtdesc)
VIDIOC_G_CTRL = _IOWR("V", 27, v4l2_control)
VIDIOC_S_CTRL = _IOWR("V", 28, v4l2_control)
VIDIOC_QUERYCTRL = _IOWR("V", 36, v4l2_queryctrl)
VIDIOC_QUERYMENU = _IOWR("V", 37, v4l2_querymenu)
VIDIOC_ENUM_FRAMESIZES = _IOWR("V", 74, v4l2_frmsizeenum)
VIDIOC_ENUM_FRAMEINTERVALS = _IOWR("V", 75, v4l2_frmivalenum)

V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000

V4L2_FRMSIZE_TYPE_DISCRETE = 1
V4L2_FRMIVAL_TYPE_DISCRETE = 1

# control types
CT_INTEGER, CT_BOOLEAN, CT_MENU, CT_BUTTON = 1, 2, 3, 4
CT_INTEGER64, CT_CTRL_CLASS, CT_STRING, CT_BITMASK, CT_INTEGER_MENU = 5, 6, 7, 8, 9
CTRL_TYPE_NAMES = {1: "int", 2: "bool", 3: "menu", 4: "button", 5: "int64",
                   6: "class", 7: "string", 8: "bitmask", 9: "intmenu"}

# control flags
CF_DISABLED, CF_GRABBED, CF_READ_ONLY, CF_UPDATE = 0x01, 0x02, 0x04, 0x08
CF_INACTIVE, CF_SLIDER, CF_WRITE_ONLY, CF_VOLATILE = 0x10, 0x20, 0x40, 0x80
CF_NEXT_CTRL = 0x80000000
CTRL_FLAG_NAMES = {CF_DISABLED: "disabled", CF_GRABBED: "grabbed",
                   CF_READ_ONLY: "read-only", CF_UPDATE: "update",
                   CF_INACTIVE: "inactive", CF_SLIDER: "slider",
                   CF_WRITE_ONLY: "write-only", CF_VOLATILE: "volatile"}

V4L2_CID_BASE = 0x00980900          # user controls
V4L2_CID_CAMERA_CLASS_BASE = 0x009A0900


def _cstr(arr):
    return bytes(arr).split(b"\0", 1)[0].decode("utf-8", "replace")


def fourcc_to_str(v):
    return v.to_bytes(4, "little").decode("ascii", "replace")


def flags_to_str(flags):
    return ",".join(n for b, n in CTRL_FLAG_NAMES.items() if flags & b) or "-"


@dataclass
class Control:
    id: int
    type: int
    name: str
    minimum: int
    maximum: int
    step: int
    default: int
    flags: int
    menu: list = field(default_factory=list)  # [(index, label)]


@dataclass(frozen=True)
class VideoMode:
    fourcc: str
    width: int
    height: int
    fps: float

    def label(self):
        return f"{self.fourcc}  {self.width}x{self.height}  @ {self.fps:g} fps"


class V4L2Device:
    """Thin wrapper around a V4L2 device node used for queries and controls.
    (V4L2 allows several opens of one node: OpenCV streams on its own file
    descriptor while we change controls on this one.)"""

    def __init__(self, path):
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def _ioctl(self, req, arg):
        fcntl.ioctl(self.fd, req, arg, True)
        return arg

    # ---- capabilities ---------------------------------------------------
    def querycap(self):
        cap = self._ioctl(VIDIOC_QUERYCAP, v4l2_capability())
        caps = cap.device_caps if cap.capabilities & V4L2_CAP_DEVICE_CAPS else cap.capabilities
        v = cap.version
        return {"driver": _cstr(cap.driver), "card": _cstr(cap.card),
                "bus_info": _cstr(cap.bus_info),
                "version": f"{v >> 16}.{(v >> 8) & 0xFF}.{v & 0xFF}",
                "is_capture": bool(caps & V4L2_CAP_VIDEO_CAPTURE)}

    # ---- formats / sizes / frame rates ---------------------------------
    def enum_formats(self):
        out, i = [], 0
        while True:
            fd = v4l2_fmtdesc(index=i, type=V4L2_BUF_TYPE_VIDEO_CAPTURE)
            try:
                self._ioctl(VIDIOC_ENUM_FMT, fd)
            except OSError:
                break
            out.append((fd.pixelformat, fourcc_to_str(fd.pixelformat), _cstr(fd.description)))
            i += 1
        return out

    def enum_framesizes(self, pixfmt):
        out, i = [], 0
        while True:
            fs = v4l2_frmsizeenum(index=i, pixel_format=pixfmt)
            try:
                self._ioctl(VIDIOC_ENUM_FRAMESIZES, fs)
            except OSError:
                break
            if fs.type == V4L2_FRMSIZE_TYPE_DISCRETE:
                out.append((fs.u.discrete.width, fs.u.discrete.height))
            else:  # stepwise / continuous: offer min and max
                sw = fs.u.stepwise
                out += [(sw.max_width, sw.max_height), (sw.min_width, sw.min_height)]
                break
            i += 1
        return out

    def enum_frame_rates(self, pixfmt, w, h):
        out, i = [], 0
        while True:
            fi = v4l2_frmivalenum(index=i, pixel_format=pixfmt, width=w, height=h)
            try:
                self._ioctl(VIDIOC_ENUM_FRAMEINTERVALS, fi)
            except OSError:
                break
            fracts = [fi.u.discrete] if fi.type == V4L2_FRMIVAL_TYPE_DISCRETE \
                else [fi.u.stepwise.min, fi.u.stepwise.max]
            for f in fracts:
                if f.numerator:
                    out.append(round(f.denominator / f.numerator, 3))
            if fi.type != V4L2_FRMIVAL_TYPE_DISCRETE:
                break
            i += 1
        return sorted(set(out), reverse=True)

    def enum_modes(self):
        modes = []
        for pixfmt, fcc, _desc in self.enum_formats():
            for w, h in self.enum_framesizes(pixfmt):
                rates = self.enum_frame_rates(pixfmt, w, h) or [0.0]
                for fps in rates:
                    modes.append(VideoMode(fcc, w, h, fps))
        return modes

    # ---- controls -------------------------------------------------------
    def _make_control(self, qc):
        c = Control(qc.id, qc.type, _cstr(qc.name), qc.minimum, qc.maximum,
                    qc.step, qc.default_value, qc.flags)
        if c.type in (CT_MENU, CT_INTEGER_MENU):
            for idx in range(max(c.minimum, 0), c.maximum + 1):
                qm = v4l2_querymenu(id=c.id, index=idx)
                try:
                    self._ioctl(VIDIOC_QUERYMENU, qm)
                except OSError:
                    continue  # sparse menus are allowed
                label = _cstr(qm.u.name) if c.type == CT_MENU else str(qm.u.value)
                c.menu.append((idx, label))
        return c

    def query_control(self, cid):
        qc = self._ioctl(VIDIOC_QUERYCTRL, v4l2_queryctrl(id=cid))
        return Control(qc.id, qc.type, _cstr(qc.name), qc.minimum, qc.maximum,
                       qc.step, qc.default_value, qc.flags)

    def query_controls(self):
        ctrls, qid = [], CF_NEXT_CTRL
        while True:
            qc = v4l2_queryctrl(id=qid)
            try:
                self._ioctl(VIDIOC_QUERYCTRL, qc)
            except OSError:
                break
            if not qc.flags & CF_DISABLED:
                ctrls.append(self._make_control(qc))
            qid = qc.id | CF_NEXT_CTRL
        if ctrls:
            return ctrls
        # Fallback for very old drivers without NEXT_CTRL support
        for base, count in ((V4L2_CID_BASE, 64), (V4L2_CID_CAMERA_CLASS_BASE, 48)):
            for cid in range(base, base + count):
                qc = v4l2_queryctrl(id=cid)
                try:
                    self._ioctl(VIDIOC_QUERYCTRL, qc)
                except OSError:
                    continue
                if not qc.flags & CF_DISABLED:
                    ctrls.append(self._make_control(qc))
        return ctrls

    def get_control(self, cid):
        return self._ioctl(VIDIOC_G_CTRL, v4l2_control(id=cid)).value

    def set_control(self, cid, value):
        self._ioctl(VIDIOC_S_CTRL, v4l2_control(id=cid, value=int(value)))


def print_device_info(dev):
    cap = dev.querycap()
    print(f"\n=== {dev.path}: {cap['card']}  (driver {cap['driver']} {cap['version']}, "
          f"bus {cap['bus_info']})")
    if not cap["is_capture"]:
        print("    !! this node is NOT a video-capture node (UVC metadata node?)")
    print("\n--- Formats / resolutions / frame rates ---")
    for pixfmt, fcc, desc in dev.enum_formats():
        print(f"  [{fcc}] {desc}")
        for w, h in dev.enum_framesizes(pixfmt):
            rates = dev.enum_frame_rates(pixfmt, w, h)
            print(f"      {w:5d}x{h:<5d} : " + ", ".join(f"{r:g}" for r in rates) + " fps")
    print("\n--- Controls ---")
    for c in dev.query_controls():
        if c.type == CT_CTRL_CLASS:
            print(f"  {c.name}")
            continue
        try:
            val = dev.get_control(c.id) if c.type not in (CT_BUTTON, CT_INTEGER64, CT_STRING) else "-"
        except OSError:
            val = "?"
        print(f"    0x{c.id:08x} {c.name:<34s} {CTRL_TYPE_NAMES.get(c.type, c.type):>7s} "
              f"min={c.minimum} max={c.maximum} step={c.step} default={c.default} "
              f"value={val} flags={flags_to_str(c.flags)}")
        for idx, label in c.menu:
            print(f"          {idx}: {label}")
    print()


# =============================================================================
#  Capture thread (OpenCV, V4L2 backend)
# =============================================================================

class CaptureThread(threading.Thread):
    def __init__(self, path, mode):
        super().__init__(daemon=True)
        self.path, self.mode = path, mode
        self._lock = threading.Lock()
        self._frame, self._frame_id = None, 0
        self._running = True
        self.fps = 0.0
        self.error = None
        self.actual = None  # (fourcc, w, h, fps) actually negotiated

    def stop(self):
        self._running = False

    def latest(self):
        with self._lock:
            return self._frame_id, self._frame

    def run(self):
        cap = cv2.VideoCapture(self.path, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.error = f"OpenCV could not open {self.path}"
            return
        m = self.mode
        # Order matters: FOURCC first, then size, then fps
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*m.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, m.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, m.height)
        if m.fps:
            cap.set(cv2.CAP_PROP_FPS, m.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)  # keep latency low
        fcc = int(cap.get(cv2.CAP_PROP_FOURCC))
        self.actual = (fourcc_to_str(fcc) if fcc else "?",
                       int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                       int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                       cap.get(cv2.CAP_PROP_FPS))

        fails, n, t0 = 0, 0, time.monotonic()
        while self._running:
            ok, frame = cap.read()
            if not ok or frame is None:
                fails += 1
                if fails > 100:
                    self.error = "Camera stopped delivering frames"
                    break
                time.sleep(0.005)
                continue
            fails = 0
            with self._lock:
                self._frame = frame
                self._frame_id += 1
            n += 1
            dt = time.monotonic() - t0
            if dt >= 1.0:
                self.fps, n, t0 = n / dt, 0, time.monotonic()
        cap.release()


# =============================================================================
#  Control widgets
# =============================================================================

BLOCKING_FLAGS = CF_DISABLED | CF_READ_ONLY | CF_INACTIVE | CF_GRABBED


class BaseCtrlWidget(QtWidgets.QWidget):
    def __init__(self, panel, ctrl):
        super().__init__()
        self.panel, self.ctrl = panel, ctrl
        self.setToolTip(f"{ctrl.name}\nid 0x{ctrl.id:08x}, type {CTRL_TYPE_NAMES.get(ctrl.type)}\n"
                        f"range {ctrl.minimum}..{ctrl.maximum}, step {ctrl.step}, "
                        f"default {ctrl.default}")

    def write(self, value):
        self.panel.write_control(self.ctrl, value)

    def reset(self):
        if self.ctrl.type != CT_BUTTON:
            self.write(self.ctrl.default)

    def busy(self):  # True while the user is interacting -> skip refresh
        return False

    def apply_state(self, ctrl, value):
        self.setEnabled(not ctrl.flags & BLOCKING_FLAGS)

    def _reset_button(self):
        b = QtWidgets.QToolButton()
        b.setText("↺")
        b.setToolTip(f"Reset to default ({self.ctrl.default})")
        b.clicked.connect(self.reset)
        return b


class IntCtrlWidget(BaseCtrlWidget):
    def __init__(self, panel, ctrl):
        super().__init__(panel, ctrl)
        g = QtWidgets.QGridLayout(self)
        g.setContentsMargins(0, 2, 0, 2)
        self.label = QtWidgets.QLabel(ctrl.name)
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.spin = QtWidgets.QSpinBox()
        self.spin.setKeyboardTracking(False)
        self.spin.setFixedWidth(78)
        self._set_range(ctrl)
        g.addWidget(self.label, 0, 0, 1, 3)
        g.addWidget(self.slider, 1, 0)
        g.addWidget(self.spin, 1, 1)
        g.addWidget(self._reset_button(), 1, 2)
        self.slider.valueChanged.connect(self._on_value)
        self.spin.valueChanged.connect(self._on_value)

    def _set_range(self, c):
        step = max(c.step, 1)
        for w in (self.slider, self.spin):
            w.blockSignals(True)
            w.setRange(c.minimum, c.maximum)
            w.setSingleStep(step)
            w.blockSignals(False)
        self.slider.setPageStep(max(step, (c.maximum - c.minimum) // 10))
        self.ctrl.minimum, self.ctrl.maximum, self.ctrl.step = c.minimum, c.maximum, c.step

    def _snap(self, v):
        step = max(self.ctrl.step, 1)
        v = self.ctrl.minimum + round((v - self.ctrl.minimum) / step) * step
        return max(self.ctrl.minimum, min(self.ctrl.maximum, v))

    def _show(self, v):
        for w in (self.slider, self.spin):
            w.blockSignals(True)
            w.setValue(v)
            w.blockSignals(False)

    def _on_value(self, v):
        v = self._snap(v)
        self._show(v)
        self.write(v)

    def busy(self):
        return self.slider.isSliderDown() or self.spin.hasFocus()

    def apply_state(self, ctrl, value):
        super().apply_state(ctrl, value)
        if (ctrl.minimum, ctrl.maximum, ctrl.step) != \
                (self.ctrl.minimum, self.ctrl.maximum, self.ctrl.step):
            self._set_range(ctrl)  # some cameras change e.g. exposure range with fps
        if value is not None:
            self._show(value)


class BoolCtrlWidget(BaseCtrlWidget):
    def __init__(self, panel, ctrl):
        super().__init__(panel, ctrl)
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(0, 2, 0, 2)
        self.box = QtWidgets.QCheckBox(ctrl.name)
        h.addWidget(self.box, 1)
        h.addWidget(self._reset_button())
        self.box.toggled.connect(lambda on: self.write(1 if on else 0))

    def apply_state(self, ctrl, value):
        super().apply_state(ctrl, value)
        if value is not None:
            self.box.blockSignals(True)
            self.box.setChecked(bool(value))
            self.box.blockSignals(False)


class MenuCtrlWidget(BaseCtrlWidget):
    def __init__(self, panel, ctrl):
        super().__init__(panel, ctrl)
        g = QtWidgets.QGridLayout(self)
        g.setContentsMargins(0, 2, 0, 2)
        self.combo = QtWidgets.QComboBox()
        for idx, label in ctrl.menu:
            self.combo.addItem(label, idx)
        g.addWidget(QtWidgets.QLabel(ctrl.name), 0, 0, 1, 2)
        g.addWidget(self.combo, 1, 0)
        g.addWidget(self._reset_button(), 1, 1)
        self.combo.activated.connect(lambda i: self.write(self.combo.itemData(i)))

    def busy(self):
        return self.combo.view().isVisible()

    def apply_state(self, ctrl, value):
        super().apply_state(ctrl, value)
        if value is not None:
            i = self.combo.findData(value)
            self.combo.blockSignals(True)
            self.combo.setCurrentIndex(i)
            self.combo.blockSignals(False)


class ButtonCtrlWidget(BaseCtrlWidget):
    def __init__(self, panel, ctrl):
        super().__init__(panel, ctrl)
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(0, 2, 0, 2)
        b = QtWidgets.QPushButton(ctrl.name)
        b.clicked.connect(lambda: self.write(1))
        h.addWidget(b)


WIDGET_FOR_TYPE = {CT_INTEGER: IntCtrlWidget, CT_BOOLEAN: BoolCtrlWidget,
                   CT_MENU: MenuCtrlWidget, CT_INTEGER_MENU: MenuCtrlWidget,
                   CT_BUTTON: ButtonCtrlWidget}


class ControlsPanel(QtWidgets.QWidget):
    status = Signal(str)

    def __init__(self, dev):
        super().__init__()
        self.dev = dev
        self.widgets = {}
        vbox = QtWidgets.QVBoxLayout(self)
        vbox.setContentsMargins(4, 4, 4, 4)

        group, layout, groups = None, None, []
        for c in dev.query_controls():
            if c.type == CT_CTRL_CLASS:
                group = QtWidgets.QGroupBox(c.name)
                layout = QtWidgets.QVBoxLayout(group)
                groups.append(group)
                vbox.addWidget(group)
                continue
            cls = WIDGET_FOR_TYPE.get(c.type)
            if cls is None:  # int64 / string / bitmask: not editable here
                continue
            if group is None:
                group = QtWidgets.QGroupBox("Controls")
                layout = QtWidgets.QVBoxLayout(group)
                groups.append(group)
                vbox.addWidget(group)
            w = cls(self, c)
            layout.addWidget(w)
            self.widgets[c.id] = w
        for g in groups:
            if g.layout().count() == 0:
                g.hide()
        if not self.widgets:
            vbox.addWidget(QtWidgets.QLabel("This device exposes no controls."))
        vbox.addStretch(1)

        # coalesce many writes (slider drags) into one refresh
        self._refresh_timer = QtCore.QTimer(self, singleShot=True, interval=120)
        self._refresh_timer.timeout.connect(self.refresh_all)
        self.refresh_all()

    def write_control(self, ctrl, value):
        try:
            self.dev.set_control(ctrl.id, value)
        except OSError as e:
            self.status.emit(f"{ctrl.name}: {os.strerror(e.errno)}")
        self._refresh_timer.start()

    def refresh_all(self):
        for cid, w in self.widgets.items():
            if w.busy():
                continue
            try:
                c = self.dev.query_control(cid)
            except OSError:
                continue
            value = None
            if c.type != CT_BUTTON and not c.flags & CF_WRITE_ONLY:
                try:
                    value = self.dev.get_control(cid)
                except OSError:
                    pass
            w.apply_state(c, value)

    def reset_all(self):
        # two passes: auto-modes first switch, then dependent manual values
        for _ in range(2):
            for w in self.widgets.values():
                if w.ctrl.type == CT_BUTTON:
                    continue
                try:
                    self.dev.set_control(w.ctrl.id, w.ctrl.default)
                except OSError:
                    pass
        self.refresh_all()
        self.status.emit("All controls reset to defaults")


# =============================================================================
#  Main window
# =============================================================================

class MainWindow(QtWidgets.QMainWindow):
    PANEL_WIDTH = 400

    def __init__(self, dev, modes, mode, outdir, quality):
        super().__init__()
        self.dev, self.modes, self.outdir = dev, modes, outdir
        self.capture = None
        self._last_id = -1
        info = dev.querycap()
        self.setWindowTitle(f"{info['card']} — {dev.path}")

        # --- video area ---
        self.video = QtWidgets.QLabel("Starting camera…")
        self.video.setAlignment(QtCore.Qt.AlignCenter)
        self.video.setMinimumSize(320, 240)
        self.video.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)
        self.video.setStyleSheet("background:#111; color:#aaa;")

        # --- right panel ---
        right = QtWidgets.QWidget()
        right.setFixedWidth(self.PANEL_WIDTH)
        rv = QtWidgets.QVBoxLayout(right)
        rv.setContentsMargins(0, 0, 0, 0)

        dev_box = QtWidgets.QGroupBox("Device")
        dl = QtWidgets.QVBoxLayout(dev_box)
        lbl = QtWidgets.QLabel(f"<b>{info['card']}</b><br>{dev.path} · {info['driver']} "
                               f"{info['version']}<br>{info['bus_info']}")
        lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        dl.addWidget(lbl)
        self.mode_combo = QtWidgets.QComboBox()
        for m in modes:
            self.mode_combo.addItem(m.label(), m)
        if mode in modes:
            self.mode_combo.setCurrentIndex(modes.index(mode))
        self.mode_combo.activated.connect(
            lambda i: self.start_capture(self.mode_combo.itemData(i)))
        dl.addWidget(QtWidgets.QLabel("Video mode:"))
        dl.addWidget(self.mode_combo)
        rv.addWidget(dev_box)

        self.panel = ControlsPanel(dev)
        self.panel.status.connect(lambda s: self.statusBar().showMessage(s, 4000))
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setWidget(self.panel)
        rv.addWidget(scroll, 1)

        bottom = QtWidgets.QGridLayout()
        reset_btn = QtWidgets.QPushButton("Reset all controls")
        reset_btn.clicked.connect(self.panel.reset_all)
        self.quality = QtWidgets.QSpinBox()
        self.quality.setRange(1, 100)
        self.quality.setValue(quality)
        self.quality.setPrefix("JPEG quality ")
        snap_btn = QtWidgets.QPushButton("📷  Snapshot (JPEG)   [Space]")
        snap_btn.setMinimumHeight(40)
        snap_btn.setStyleSheet("font-weight:bold;")
        snap_btn.clicked.connect(self.snapshot)
        bottom.addWidget(reset_btn, 0, 0)
        bottom.addWidget(self.quality, 0, 1)
        bottom.addWidget(snap_btn, 1, 0, 1, 2)
        rv.addLayout(bottom)

        central = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(central)
        h.setContentsMargins(4, 4, 4, 4)
        h.addWidget(self.video, 1)
        h.addWidget(right)
        self.setCentralWidget(central)

        self.stat_label = QtWidgets.QLabel()
        self.statusBar().addPermanentWidget(self.stat_label)
        QtWidgets.QShortcut(QtGui.QKeySequence("Space"), self, activated=self.snapshot) \
            if hasattr(QtWidgets, "QShortcut") else \
            QtGui.QShortcut(QtGui.QKeySequence("Space"), self, activated=self.snapshot)

        self.frame_timer = QtCore.QTimer(self, interval=10)
        self.frame_timer.timeout.connect(self.update_frame)
        self.frame_timer.start()
        self.ctrl_timer = QtCore.QTimer(self, interval=1000)
        self.ctrl_timer.timeout.connect(self.panel.refresh_all)
        self.ctrl_timer.start()

        self.resize(1400, 820)
        self.start_capture(mode)

    # --- capture management ---
    def start_capture(self, mode):
        self.stop_capture()
        self._last_id = -1
        self.video.setText(f"Opening {mode.label()} …")
        self.capture = CaptureThread(self.dev.path, mode)
        self.capture.start()
        self.statusBar().showMessage(f"Requested {mode.label()}", 3000)

    def stop_capture(self):
        if self.capture:
            self.capture.stop()
            self.capture.join(timeout=3)
            self.capture = None

    # --- display ---
    def update_frame(self):
        cap = self.capture
        if cap is None:
            return
        if cap.error:
            self.video.setText(cap.error)
            self.statusBar().showMessage(cap.error)
            self.capture = None
            return
        fid, frame = cap.latest()
        if frame is None or fid == self._last_id:
            return
        self._last_id = fid
        if frame.ndim == 2:
            rgb = cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB)
        else:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        fh, fw = rgb.shape[:2]
        lw, lh = self.video.width(), self.video.height()
        scale = min(lw / fw, lh / fh)
        if scale < 1.0:  # downscale with OpenCV (fast), keeps aspect ratio
            rgb = cv2.resize(rgb, (max(1, int(fw * scale)), max(1, int(fh * scale))),
                             interpolation=cv2.INTER_LINEAR)
        rgb = np.ascontiguousarray(rgb)
        h, w = rgb.shape[:2]
        img = QtGui.QImage(rgb.data, w, h, rgb.strides[0], QtGui.QImage.Format_RGB888)
        pix = QtGui.QPixmap.fromImage(img)
        if scale > 1.0:
            pix = pix.scaled(self.video.size(), QtCore.Qt.KeepAspectRatio,
                             QtCore.Qt.SmoothTransformation)
        self.video.setPixmap(pix)

        if cap.actual:
            f, aw, ah, afps = cap.actual
            self.stat_label.setText(f"{f} {fw}x{fh}  |  driver fps {afps:g}  |  "
                                    f"measured {cap.fps:.1f} fps")

    # --- snapshot ---
    def snapshot(self):
        if not self.capture:
            return
        _, frame = self.capture.latest()
        if frame is None:
            self.statusBar().showMessage("No frame available yet", 3000)
            return
        os.makedirs(self.outdir, exist_ok=True)
        t = time.time()
        name = time.strftime("snapshot_%Y%m%d_%H%M%S", time.localtime(t)) + \
            f"_{int((t % 1) * 1000):03d}.jpg"
        path = os.path.join(self.outdir, name)
        ok = cv2.imwrite(path, frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality.value()])
        msg = f"Saved {path}  ({frame.shape[1]}x{frame.shape[0]})" if ok \
            else f"Failed to write {path}"
        print(msg)
        self.statusBar().showMessage(msg, 5000)

    def closeEvent(self, ev):
        self.frame_timer.stop()
        self.ctrl_timer.stop()
        self.stop_capture()
        self.dev.close()
        super().closeEvent(ev)


# =============================================================================
#  main
# =============================================================================

def pick_mode(modes, args):
    """Choose the requested mode, or the best one (largest resolution, then
    highest fps, MJPG preferred on ties)."""
    cand = modes
    if args.fourcc:
        cand = [m for m in cand if m.fourcc.strip() == args.fourcc.upper().strip()] or cand
    if args.width and args.height:
        exact = [m for m in cand if (m.width, m.height) == (args.width, args.height)]
        cand = exact or cand
    if args.fps:
        best_fps = min(cand, key=lambda m: abs(m.fps - args.fps)).fps
        cand = [m for m in cand if m.fps == best_fps]
    return max(cand, key=lambda m: (m.width * m.height, m.fps, m.fourcc == "MJPG"))


def main():
    ap = argparse.ArgumentParser(description="V4L2 camera viewer with control panel")
    ap.add_argument("-d", "--device", default="/dev/video0")
    ap.add_argument("--fourcc", help="pixel format, e.g. MJPG, YUYV, NV12")
    ap.add_argument("--width", type=int)
    ap.add_argument("--height", type=int)
    ap.add_argument("--fps", type=float)
    ap.add_argument("-o", "--outdir", default=".", help="snapshot folder")
    ap.add_argument("-q", "--quality", type=int, default=95, help="JPEG quality 1-100")
    ap.add_argument("--list", action="store_true", help="print V4L2 info and exit")
    args = ap.parse_args()

    try:
        dev = V4L2Device(args.device)
    except OSError as e:
        sys.exit(f"Cannot open {args.device}: {e.strerror}  "
                 f"(is your user in the 'video' group?)")

    print_device_info(dev)
    if args.list:
        return

    if not dev.querycap()["is_capture"]:
        sys.exit(f"{args.device} is not a capture node. Try another /dev/videoN "
                 f"(see: v4l2-ctl --list-devices)")
    modes = dev.enum_modes()
    if not modes:
        sys.exit("The device reports no capture formats.")
    mode = pick_mode(modes, args)
    print(f"Starting with: {mode.label()}")

    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(dev, modes, mode, os.path.expanduser(args.outdir), args.quality)
    win.show()
    sys.exit(app.exec() if hasattr(app, "exec") else app.exec_())


if __name__ == "__main__":
    main()
