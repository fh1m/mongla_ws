"""A mailbox, not a queue: always the newest frame, with the kernel's timestamp.

Why this exists, in one measurement
-----------------------------------
Ask the driver for a frame after the consumer has been busy for 400 ms and this
is what four policies return (Sonix 640x360@60, 4 buffers, kernel timestamps):

    A  plain read()                        396.1 ms old   the old WebcamCamera
    B  drain the queue, take the last       348.1 ms old   the standard recipe
    C  drain, then wait for a new frame      12.0 ms old   blocks 28 ms
    D  keep-up thread (this class)           16.9 ms old   blocks 0 ms

**B is the advice in every reference on this problem and it recovers 12 % of
the staleness.** The reason is a fact about V4L2 that the advice does not
account for, and that this code was written after measuring:

    When the buffers are full the driver keeps the oldest frames and drops
    Every new one.

Verified off the driver's own `sequence` counter, on two cameras from different
vendors: stall 400 ms at 60 fps and the queue holds sequence +1..+4 -- the four
frames from the START of the stall. Frames +5..+24 were never captured at all,
because the kernel had no free buffer to put them in. So the queue is not a
backlog of recent frames you can skip through; it is a fossil record of the
moment the consumer stalled, and "drop the stale ones" empties a fossil record
and hands you the least-old fossil.

That leaves two ways to be fresh, and only one of them is free:

  * drain and then wait (C). Correct, and it blocks a frame period.
  * never let the queue fill (D, this class). A thread that dequeues
    continuously and requeues immediately means the driver ALWAYS has a free
    buffer, so it never drops a frame and the newest one is always about one
    frame old. Nothing blocks.

Measured under a busy consumer (25 ms of work per tick, the shape of an
inference): 22.4 ms median, 31.95 ms p95 -- bounded, no tail -- with the
consumer's own tick at 33.39/33.40 ms median/p95, i.e. no GIL starvation. The
pump held the camera's full 62.5 Hz with 0 sequence gaps.

What this is not
----------------
It is not a faster camera. The frame is ~1.0-1.5 frame periods old no matter
what, because that is how long the sensor and the USB isochronous transfer
take. This removes the QUEUEING on top of that, which is the part that grows
without bound when the consumer is slow.

Buffer count is not a lever, which is worth stating because the code this
replaces set `CAP_PROP_BUFFERSIZE = 1` with the comment "avoid stale frames".
Measured under this class at 2/3/4/6/8 buffers: 26.4-26.6 ms median and
35.3-35.5 ms p95, flat within noise, 1 dropped frame in ~400 at every setting.
The pump is what fixes staleness; the buffer count only decides how much slack
there is before the driver starts dropping -- which matters once the pump
shares a process with a detector (`_NBUF`).

The timestamp is the other half
-------------------------------
`FrameMeta.stamp_monotonic` is the kernel's capture time, not the time this
code got around to looking. Everything downstream that reasons about age --
`_freshness`, the coast ladder, `is_new_frame`, the fire gate -- is only as
honest as that field, and stamping it at publish time (which is what the ROS
node did) makes every one of those measure age-since-publish and be
structurally blind to exactly the latency this class exists to remove.
"""

from __future__ import annotations

import ctypes
import fcntl
import mmap
import os
import select
import threading
import time
import uuid
from typing import Optional, Tuple

import cv2
import numpy as np

from .camera import Camera, FrameMeta

# ---- the slice of videodev2.h we need -------------------------------------- #
VIDIOC_G_FMT = 0xC0D05604
VIDIOC_S_FMT = 0xC0D05605
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0585609
VIDIOC_QBUF = 0xC058560F
VIDIOC_DQBUF = 0xC0585611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
VIDIOC_G_PARM = 0xC0CC5615
VIDIOC_S_PARM = 0xC0CC5616
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C
VIDIOC_QUERYCTRL = 0xC0445624

# The controls a profile may set, by the names `v4l2-ctl --list-ctrls` prints.
# A name not here is a configuration error and refuses at startup: a control
# that silently did not apply is how the cameras ran in auto exposure with a
# falling frame rate while a mission line believed it had fixed the exposure.
CONTROLS = {
    'auto_exposure':              0x009A0901,   # 1 manual, 3 aperture priority
    'exposure_time_absolute':     0x009A0902,   # 100 us units
    'exposure_dynamic_framerate': 0x009A0903,   # 1 lets auto exposure slow the rate
    'gain':                       0x00980913,
    'brightness':                 0x00980900,
    'contrast':                   0x00980901,
    'gamma':                      0x00980910,
    'sharpness':                  0x0098091B,
    'backlight_compensation':     0x0098091C,
    'power_line_frequency':       0x00980918,
}

V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_NONE = 1
V4L2_BUF_FLAG_ERROR = 0x00000040
V4L2_BUF_FLAG_TIMESTAMP_MASK = 0x0000E000
V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC = 0x00002000
# WHICH INSTANT the stamp marks -- a separate field from which CLOCK it is on,
# and the one nobody read (issue #34). `uvcvideo`, which serves both vehicle
# cameras, sets SOE: start of exposure. Both cameras send the UVC PTS and SCR
# (the camera's own clock in every payload header, 2026-11-18), from which the
# driver recovers that instant on CLOCK_MONOTONIC; the Sonix's 120 fps stamps
# step 8.000 ms +- 3 us. A mid-exposure correction must ADD half the exposure.
V4L2_BUF_FLAG_TSTAMP_SRC_MASK = 0x00070000
V4L2_BUF_FLAG_TSTAMP_SRC_EOF = 0x00000000
V4L2_BUF_FLAG_TSTAMP_SRC_SOE = 0x00010000


def parse_controls(text) -> dict:
    """'name=value, name=value' -> {name: int}; unknown names and non-integers
    raise, naming the bad entry. A launch argument cannot carry a dict, so the
    controls a deck sets on the day travel as this string."""
    out = {}
    for item in str(text or '').replace(';', ',').split(','):
        item = item.strip()
        if not item:
            continue
        name, sep, value = item.partition('=')
        name = name.strip()
        if not sep or name not in CONTROLS:
            raise ValueError(f'camera control {item!r}: want name=value, name one of {sorted(CONTROLS)}')
        try:
            out[name] = int(value.strip())
        except ValueError:
            raise ValueError(f'camera control {item!r}: value is not an integer') from None
    return out


def exposure_controls(exposure_us, auto_mode=None) -> dict:
    """A shutter in microseconds as the controls that set it: manual mode and
    the time in V4L2's 100 us units. 0 hands exposure back to the camera, in
    the auto mode it powered up in (`auto_mode`; nothing when that is unknown)."""
    us = float(exposure_us or 0)
    if us > 0:
        return {'auto_exposure': 1, 'exposure_time_absolute': max(1, round(us / 100.0))}
    return {} if auto_mode is None else {'auto_exposure': int(auto_mode)}


def stamp_source(flags: int) -> str:
    """'eof' | 'soe' | 'unknown' for a buffer's flags."""
    src = int(flags) & V4L2_BUF_FLAG_TSTAMP_SRC_MASK
    if src == V4L2_BUF_FLAG_TSTAMP_SRC_SOE:
        return 'soe'
    if src == V4L2_BUF_FLAG_TSTAMP_SRC_EOF:
        return 'eof'
    return 'unknown'


#: The pixel formats this reader decodes. GREY is 8-bit monochrome, what a
#: mono sensor's bridge offers when it does not compress.
DECODED_FOURCCS = ('MJPG', 'YUYV', 'GREY')


def require_decodable(fourcc: str, device) -> None:
    """Refuse a granted format nothing here decodes: read as another one it
    is garbage or nothing, every frame, with the camera reading healthy
    (vl_7 M1)."""
    if fourcc not in DECODED_FOURCCS:
        raise ValueError(f'v4l2: {device!r} granted {fourcc!r}; only '
                         f'{", ".join(DECODED_FOURCCS)} are decoded')


def _fourcc(s: str) -> int:
    return (ord(s[0]) | (ord(s[1]) << 8) | (ord(s[2]) << 16) | (ord(s[3]) << 24))


class _Timeval(ctypes.Structure):
    _fields_ = [('tv_sec', ctypes.c_long), ('tv_usec', ctypes.c_long)]


class _Timecode(ctypes.Structure):
    _fields_ = [('type', ctypes.c_uint32), ('flags', ctypes.c_uint32),
                ('frames', ctypes.c_uint8), ('seconds', ctypes.c_uint8),
                ('minutes', ctypes.c_uint8), ('hours', ctypes.c_uint8),
                ('userbits', ctypes.c_uint8 * 4)]


class _Buffer(ctypes.Structure):
    # `m` is a UNION -- offset / userptr / planes / fd overlay each other.
    # Sequential fields push `length` past the struct and mmap() fails EINVAL.
    class _M(ctypes.Union):
        _fields_ = [('offset', ctypes.c_uint32), ('userptr', ctypes.c_ulong),
                    ('planes', ctypes.c_void_p), ('fd', ctypes.c_int32)]

    _fields_ = [('index', ctypes.c_uint32), ('type', ctypes.c_uint32),
                ('bytesused', ctypes.c_uint32), ('flags', ctypes.c_uint32),
                ('field', ctypes.c_uint32), ('timestamp', _Timeval),
                ('timecode', _Timecode), ('sequence', ctypes.c_uint32),
                ('memory', ctypes.c_uint32), ('m', _M),
                ('length', ctypes.c_uint32), ('reserved2', ctypes.c_uint32),
                ('request_fd', ctypes.c_int32)]


class _Pix(ctypes.Structure):
    _fields_ = [('width', ctypes.c_uint32), ('height', ctypes.c_uint32),
                ('pixelformat', ctypes.c_uint32), ('field', ctypes.c_uint32),
                ('bytesperline', ctypes.c_uint32), ('sizeimage', ctypes.c_uint32),
                ('colorspace', ctypes.c_uint32), ('priv', ctypes.c_uint32),
                ('flags', ctypes.c_uint32), ('ycbcr_enc', ctypes.c_uint32),
                ('quantization', ctypes.c_uint32), ('xfer_func', ctypes.c_uint32)]


class _Format(ctypes.Structure):
    # The union is 8-BYTE aligned, so the kernel pads 4 bytes after `type`.
    # Without the c_uint64 member ctypes packs the union at offset 4 and every
    # field reads four bytes early -- width lands in the padding and reads 0,
    # height reads what was really width. A `sizeof` check does NOT catch it:
    # 4 bytes moved from the back to the front leaves the same 208 total.
    # `tools/bench/v4l2_latency.py --check` compares against v4l2-ctl, which is the
    # only thing that proves a layout.
    class _U(ctypes.Union):
        _fields_ = [('pix', _Pix), ('raw', ctypes.c_uint8 * 200),
                    ('_align', ctypes.c_uint64)]

    _fields_ = [('type', ctypes.c_uint32), ('fmt', _U)]


assert _Format.fmt.offset == 8 and ctypes.sizeof(_Format) == 208, (
    f'struct v4l2_format: fmt at offset {_Format.fmt.offset} (expected 8), '
    f'size {ctypes.sizeof(_Format)} (expected 208)')


class _Requestbuffers(ctypes.Structure):
    _fields_ = [('count', ctypes.c_uint32), ('type', ctypes.c_uint32),
                ('memory', ctypes.c_uint32), ('capabilities', ctypes.c_uint32),
                ('flags', ctypes.c_uint8), ('reserved', ctypes.c_uint8 * 3)]


class _Captureparm(ctypes.Structure):
    _fields_ = [('capability', ctypes.c_uint32), ('capturemode', ctypes.c_uint32),
                ('timeperframe_num', ctypes.c_uint32),
                ('timeperframe_den', ctypes.c_uint32),
                ('extendedmode', ctypes.c_uint32), ('readbuffers', ctypes.c_uint32),
                ('reserved', ctypes.c_uint32 * 4)]


class _Control(ctypes.Structure):
    _fields_ = [('id', ctypes.c_uint32), ('value', ctypes.c_int32)]


class _Queryctrl(ctypes.Structure):
    _fields_ = [('id', ctypes.c_uint32), ('type', ctypes.c_uint32),
                ('name', ctypes.c_char * 32), ('minimum', ctypes.c_int32),
                ('maximum', ctypes.c_int32), ('step', ctypes.c_int32),
                ('default_value', ctypes.c_int32), ('flags', ctypes.c_uint32),
                ('reserved', ctypes.c_uint32 * 2)]


class _Streamparm(ctypes.Structure):
    class _U(ctypes.Union):
        _fields_ = [('capture', _Captureparm), ('raw', ctypes.c_uint8 * 200)]

    _fields_ = [('type', ctypes.c_uint32), ('parm', _U)]


class V4L2MailboxCamera(Camera):
    """USB camera with a keep-up thread and a one-deep mailbox.

    Same `Camera` interface as `WebcamCamera`, so it is a drop-in for the
    profile factory. `read()` never blocks and never returns the same frame
    twice: `FrameMeta.fresh` is False when the consumer is asking faster than
    the camera produces, which is the honest answer and what lets a control
    loop skip a tick instead of re-acting on a frame it already used.
    """

    source_kind = 'v4l2_mailbox'

    # Buffers are slack for the pump, and 4 was not enough.
    #
    # Round 30 measured buffer count as irrelevant to latency (26.4-26.6 ms
    # flat from 2 to 8) and that measurement stands -- for a pump that is
    # KEEPING UP, which it was, because nothing else was running.
    #
    # In the composed process it is not. Measured with 4 buffers, forward
    # camera, one detector at 83 Hz in the same process:
    #
    #     captured 2341   skipped_to_newest 1677   dropped_by_driver 1688
    #
    # The camera produced ~270 Hz and the pump got 156 of them; the other
    # 1688 were dropped BY THE KERNEL because no buffer was free. 4 buffers at
    # ~4 ms a frame is 16 ms of slack, and a Python thread on a busy Pi is
    # descheduled for longer than that.
    #
    # This is why skipping to the newest was not enough on its own: a full
    # queue is a FOSSIL RECORD of the moment the pump stalled -- round 30 §1 --
    # so skipping through it still yields a fossil. The frames worth having
    # were never captured. Slack is what keeps them.
    #
    # 16 buffers is about 64 ms of slack at the ~250 Hz measured above, and
    # about 270 ms at the 60 fps that pi_forward requests.
    _NBUF = 16
    _mono = False
    _bytesperline = 0

    def __init__(self, device='/dev/video0', width=640, height=360, fps=60,
                 frame_id='cam', name='cam', logger=None, fourcc='MJPG',
                 controls=None, mono=False):
        self.name = str(name)
        # One channel out, whatever the wire format: the consumer is optical
        # flow, which reads intensity only. Colour consumers need False.
        self._mono = bool(mono)
        self._frame_id = str(frame_id)
        self._log = logger
        self._device = device
        # A sequence number identifies a frame only within one stream open.
        self._source_epoch = uuid.uuid4().hex
        unknown = sorted(set(controls or {}) - set(CONTROLS))
        if unknown:
            raise ValueError(f'v4l2: unknown control(s) {unknown}; known: {sorted(CONTROLS)}')
        self._controls_asked = dict(controls or {})
        self.controls = {}
        # The camera's own auto-exposure mode: the control's DECLARED default.
        # Not its current value -- the camera keeps what the last process set,
        # and a run that died in manual left it there (2026-11-18).
        self.auto_mode = None

        self._fd = os.open(str(device), os.O_RDWR)
        try:
            self._negotiate(width, height, fps, fourcc)
            require_decodable(self._fourcc, device)
            self.auto_mode = self._default_control('auto_exposure')
            if self.auto_mode is not None and not any(
                    k in self._controls_asked
                    for k in ('auto_exposure', 'exposure_time_absolute')):
                # Exposure 0 is "the camera's own auto": said at open too, or
                # a run that died in manual leaves the next one there (M3).
                self._controls_asked = {**self._controls_asked,
                                        'auto_exposure': int(self.auto_mode)}
            self.set_controls(self._controls_asked)
            self._map_buffers()
            self._streamon()
        except Exception:
            os.close(self._fd)
            raise

        self._decoder = self.decoder()

        # The mailbox -- lock-free, by an atomic reference store.
        #
        # `self._slot = (payload, cap_t, seq)` is ONE `STORE_ATTR`, and the
        # tuple it publishes is immutable. So a reader's `s = self._slot` is
        # one `LOAD_ATTR` and either gets the whole previous frame or the whole
        # new one -- there is no state in which it can see half of each. That
        # is the atomic pointer swap; nothing else is needed for correctness.
        #
        # The buffering is by refcount, which is better than double buffering.
        # A consumer that is mid-decode holds a reference to its tuple, so the
        # pump's next store cannot touch that memory -- the old payload stays
        # alive exactly as long as someone is reading it and is freed the
        # instant they are not. A fixed pair of buffers has to reason about
        # whether the reader finished with buffer B before the writer wraps
        # back onto it; refcounting answers that by construction, and the
        # depth is "however many are actually in use" rather than two.
        #
        # The lock it replaces was measured, not assumed away: 0.198 us per
        # store, 2.0x the bare store, which is 0.001 % of a 16 ms frame. So
        # this is not a latency change and is not claimed as one. It is a
        # scheduling one: a lock is a place where the pump can be made to WAIT
        # for a consumer, and on a process whose GIL slice was measured
        # starving an I/O thread by 108 ms (see rt.py), removing every such
        # place from the capture path is worth more than the 0.2 us.
        self._slot: Optional[tuple] = None
        self._stop = threading.Event()
        # Set by the pump after each store; `wait_new` sleeps on it. An Event
        # never makes the PUMP wait for a consumer (set() only takes the
        # Condition's lock for the instant a waiter is notified), so the
        # no-wait rule above still holds.
        self._new = threading.Event()
        self._served = -1          # sequence of the frame last handed out
        self._captured = 0
        self._dropped_by_driver = 0
        # Frames dequeued and handed straight back because a NEWER one was
        # already waiting. A rising count is the pump being descheduled --
        # which is exactly what it should absorb, and this is the number that
        # says it is happening rather than leaving it to be inferred from a
        # latency figure.
        self._skipped = 0
        self._store_age_sum = 0.0
        self._store_age_max = 0.0
        self._last_seq = None
        self._consec_fail = 0
        self._decode_fail = 0
        self._qbuf_warned = False
        self._last_ok = time.monotonic()
        self._idx = 0

        self._pump = threading.Thread(target=self._pump_loop, daemon=True,
                                      name=f'v4l2-pump-{self.name}')
        self._pump.start()

        if self._log:
            self._log.info(
                f'[CAM  ] v4l2 mailbox {device!r}: {self._w}x{self._h} '
                f'@ {self._fps:.0f} {self._fourcc}, {self._nbuf} buffers, '
                f'kernel timestamps')
            if (self._w, self._h) != (int(width), int(height)):
                # The driver substitutes the nearest mode it has. Silently
                # reporting the REQUESTED size is how a measurement ends up
                # quoted at a resolution that never existed.
                self._log.warning(
                    f'[CAM  ] {device!r} substituted {self._w}x{self._h} for '
                    f'the requested {width}x{height} -- check '
                    f'`v4l2-ctl -d <dev> --list-formats-ext`')

    # ------------------------------------------------------------------ #
    #  Setup
    # ------------------------------------------------------------------ #
    def _negotiate(self, width, height, fps, fourcc):
        f = _Format()
        f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        f.fmt.pix.width = int(width)
        f.fmt.pix.height = int(height)
        f.fmt.pix.pixelformat = _fourcc(fourcc)
        f.fmt.pix.field = V4L2_FIELD_NONE
        fcntl.ioctl(self._fd, VIDIOC_S_FMT, f)

        # Read it BACK. S_FMT writes into the caller's struct, but reading a
        # second time through G_FMT is what makes "what did we actually get"
        # independent of our own struct being right about the write path.
        g = _Format()
        g.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fcntl.ioctl(self._fd, VIDIOC_G_FMT, g)
        self._w, self._h = int(g.fmt.pix.width), int(g.fmt.pix.height)
        got = int(g.fmt.pix.pixelformat)
        self._fourcc = ''.join(chr((got >> (8 * i)) & 0xFF) for i in range(4))
        # Raw rows may include driver padding. Treating it as image data
        # shifts every later row, corrupting both geometry and colour.
        self._bytesperline = int(g.fmt.pix.bytesperline)
        if self._fourcc == 'YUYV':
            self._bytesperline = self._bytesperline or self._w * 2
            if self._bytesperline < self._w * 2:
                raise ValueError('v4l2: YUYV row stride is smaller than its pixels')
        elif self._fourcc == 'GREY':
            self._bytesperline = self._bytesperline or self._w
            if self._bytesperline < self._w:
                raise ValueError('v4l2: GREY row stride is smaller than its pixels')

        p = _Streamparm()
        p.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        p.parm.capture.timeperframe_num = 1
        p.parm.capture.timeperframe_den = int(fps)
        try:
            fcntl.ioctl(self._fd, VIDIOC_S_PARM, p)
        except OSError:
            pass        # not every driver honours S_PARM; the rate is advisory
        # Read the period BACK, as G_FMT does for the format: the request struct
        # is not an answer, and a failed or zero reply used to be reported as
        # the requested rate (#555). No usable readback is an unknown rate,
        # NaN, which the node logs as unreported and the capture record as
        # null. Even a valid readback is the driver's claim, not delivery:
        # the health line measures that.
        r = _Streamparm()
        r.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        try:
            fcntl.ioctl(self._fd, VIDIOC_G_PARM, r)
            num = int(r.parm.capture.timeperframe_num)
            den = int(r.parm.capture.timeperframe_den)
        except OSError:
            num = den = 0
        self._fps = float(den) / float(num) if num > 0 and den > 0 else float('nan')

    def _default_control(self, name):
        q = _Queryctrl(CONTROLS[name])
        try:
            fcntl.ioctl(self._fd, VIDIOC_QUERYCTRL, q)
        except OSError:
            return None
        return int(q.default_value)

    def _get_control(self, name):
        g = _Control(CONTROLS[name], 0)
        try:
            fcntl.ioctl(self._fd, VIDIOC_G_CTRL, g)
        except OSError:
            return None
        return int(g.value)

    def set_controls(self, controls) -> dict:
        """Set each control and read it back; returns {name: what it reads}.

        Called at open, after the format (UVC cameras reset some controls on
        a format change), and at any time while streaming. One that does not
        hold is logged by name with what it reads, and its entry says so; it
        does not stop the camera, because a vehicle without video is worse
        than one at the camera's own setting. Exposure time is ignored while
        auto exposure is on, so the mode goes first."""
        unknown = sorted(set(controls) - set(CONTROLS))
        if unknown:
            raise ValueError(f'v4l2: unknown control(s) {unknown}; known: {sorted(CONTROLS)}')
        got_all = {}
        for name in sorted(controls, key=lambda n: n != 'auto_exposure'):
            want = int(controls[name])
            try:
                fcntl.ioctl(self._fd, VIDIOC_S_CTRL, _Control(CONTROLS[name], want))
            except OSError as exc:
                if self._log:
                    self._log.warning(f'[CAM  ] {self._device!r} {name}={want} refused: {exc}')
            got = self._get_control(name)
            got_all[name] = got
            if got != want and self._log:
                self._log.warning(f'[CAM  ] {self._device!r} {name}: asked {want}, reads {got}')
        self.controls.update(got_all)
        if got_all and self._log:
            self._log.info(f'[CAM  ] {self._device!r} controls {self.controls}')
        return got_all

    def _map_buffers(self):
        r = _Requestbuffers()
        r.count = self._NBUF
        r.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        r.memory = V4L2_MEMORY_MMAP
        fcntl.ioctl(self._fd, VIDIOC_REQBUFS, r)
        self._nbuf = int(r.count)
        if self._nbuf < 2:
            raise RuntimeError(
                f'v4l2: driver granted only {self._nbuf} buffers; a mailbox '
                f'needs at least 2 (one in flight, one being filled)')

        self._maps = []
        for i in range(self._nbuf):
            b = _Buffer()
            b.index, b.type, b.memory = (i, V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                         V4L2_MEMORY_MMAP)
            fcntl.ioctl(self._fd, VIDIOC_QUERYBUF, b)
            self._maps.append(mmap.mmap(
                self._fd, b.length, mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE, offset=b.m.offset))
            fcntl.ioctl(self._fd, VIDIOC_QBUF, b)

    def _streamon(self):
        t = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(self._fd, VIDIOC_STREAMON, t)
        self._clock_monotonic: Optional[bool] = None
        self._stamp_source: Optional[str] = None

    # ------------------------------------------------------------------ #
    #  The pump
    # ------------------------------------------------------------------ #
    def _pump_loop(self):
        """Dequeue, SKIP TO THE NEWEST, copy, requeue immediately, forever.

        Requeueing before doing anything else is the mechanism that stops the
        driver ever running out of buffers. The copy is ~2 kB-30 kB of MJPEG
        (memcpy, not a decode) and the decode happens in the consumer, where
        the cost is paid only for frames actually used.

        The skip is not an optimisation, it is the same mailbox rule one level
        Down, and leaving it out cost 13.7 ms.

        This loop used to take exactly one buffer per iteration. That is fine
        while it keeps up, and it does not keep up: it is a Python thread, and
        under a busy consumer (82 Hz of decode and inference in this process)
        it gets descheduled for longer than a frame period. The driver's queue
        then fills -- and a full V4L2 queue holds the OLDEST frames, which is
        the round-30 finding -- so the pump came back and worked through the
        backlog IN ORDER, publishing stale frames into the slot one at a time.

        Measured on the Pi, forward camera at a true 250 Hz:

            frame age at dequeue, pump alone          4.01 ms
            age when the CONSUMER's read() returned  17.69 ms
            of which our own decode                   1.95 ms

        ...leaving 13.7 ms of pure backlog, which is about one full 4-buffer
        queue at 4 ms a frame. Draining to the newest costs 0.06 ms of
        dequeue+requeue (measured by `tools/bench/v4l2_latency.py`) and hands the
        consumer a frame ~one period old instead of ~one queue old.

        The skipped buffers are requeued WITHOUT being copied -- they are the
        frames we have decided not to look at, and copying them is the work
        this whole class exists to avoid.
        """
        while not self._stop.is_set():
            try:
                b = _Buffer()
                b.type, b.memory = V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP
                fcntl.ioctl(self._fd, VIDIOC_DQBUF, b)
            except OSError:
                if self._stop.is_set():
                    return
                self._consec_fail += 1
                time.sleep(0.01)
                continue

            skipped_here = 0
            # Skip to the newest COMPLETE frame already waiting. `select` with
            # a zero timeout asks "is another one ready RIGHT NOW" without
            # blocking, so a pump that is keeping up does exactly one extra
            # syscall per frame and skips nothing.
            while True:
                try:
                    if not select.select([self._fd], [], [], 0)[0]:
                        break
                    nb = _Buffer()
                    nb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
                    nb.memory = V4L2_MEMORY_MMAP
                    fcntl.ioctl(self._fd, VIDIOC_DQBUF, nb)
                except OSError:
                    break
                # Give the older buffer straight back, uncopied.
                #
                # B23: This re-queue used to sit outside the try. `_pump_loop`
                # is a bare Thread target, so an OSError here did not skip a
                # frame -- it killed the pump thread and leaked the buffer. The
                # only thing that noticed was `is_healthy()`'s 2 s freshness
                # clock, which reports "camera went unhealthy" with no cause in
                # any log. Absence of a reason, again, standing in for a reason.
                #
                # We adopt `nb` either way: it is already dequeued and in hand,
                # so breaking out here would drop a frame we own. The OLD buffer
                # is what is lost to the driver on failure, which costs one slot
                # of the queue, not the stream.
                try:
                    fcntl.ioctl(self._fd, VIDIOC_QBUF, b)
                except OSError as exc:
                    self._consec_fail += 1
                    if self._log and not self._qbuf_warned:
                        self._qbuf_warned = True
                        self._log.warning(
                            f'[CAM  ] {self._device!r} VIDIOC_QBUF failed while '
                            f'skipping to the newest frame ({exc}). One buffer '
                            f'slot is lost; the pump continues. Repeated failures '
                            f'will trip is_healthy() via _consec_fail.')
                b = nb
                self._skipped += 1
                skipped_here += 1

            if self._stamp_source is None:
                self._stamp_source = stamp_source(b.flags)
                if self._log:
                    self._log.info(
                        f'[CAM  ] {self._device!r} stamps buffers at '
                        f'{self._stamp_source.upper()} (V4L2 TSTAMP_SRC) -- '
                        f'a mid-exposure correction must '
                        + {'soe': 'ADD', 'eof': 'SUBTRACT'}.get(
                            self._stamp_source, 'NOT GUESS')
                        + ' half the exposure')
            if self._clock_monotonic is None:
                self._clock_monotonic = (
                    (b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK)
                    == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC)
                if not self._clock_monotonic and self._log:
                    # Comparing a realtime stamp against time.monotonic()
                    # produces a plausible, meaningless age. Say so rather than
                    # let every freshness gate downstream act on it.
                    self._log.warning(
                        f'[CAM  ] {self._device!r} does not stamp buffers on '
                        f'CLOCK_MONOTONIC -- frame ages will be wrong. '
                        f'Freshness gates and the fire gate depend on this.')

            cap_t = b.timestamp.tv_sec + b.timestamp.tv_usec / 1e6
            seq = int(b.sequence)
            flags = int(b.flags)  # DQBUF evidence; QBUF may change the struct
            payload = bytes(self._maps[b.index][:b.bytesused])
            # B23 (SECOND site, found by the test written for the first). This
            # one is on the MAIN path -- it runs for every frame, not only when
            # skipping -- so an OSError here killed the pump on an ordinary
            # frame. The payload is already copied out of the mmap above, so the
            # frame itself is safe to serve; only the buffer slot is lost.
            try:
                fcntl.ioctl(self._fd, VIDIOC_QBUF, b)
            except OSError as exc:
                self._consec_fail += 1
                if self._log and not self._qbuf_warned:
                    self._qbuf_warned = True
                    self._log.warning(
                        f'[CAM  ] {self._device!r} VIDIOC_QBUF failed returning '
                        f'a buffer ({exc}). The frame is still served; one slot '
                        f'is lost. Repeated failures trip is_healthy() via '
                        f'_consec_fail.')

            if self._last_seq is not None and seq > self._last_seq + 1:
                # The driver produced frames it could not store. Under this
                # design that should be ~0; a rising count means the pump
                # itself is being starved of CPU.
                #
                # Minus our own skips. The sequence gap left by deliberately
                # discarding older buffers looks identical to a kernel drop,
                # and counting them made this number mirror `skipped` almost
                # exactly -- which read as "the kernel is dropping 1688
                # frames" and sent one round of diagnosis the wrong way.
                self._dropped_by_driver += max(
                    0, seq - self._last_seq - 1 - skipped_here)
            self._last_seq = seq
            self._captured += 1
            self._consec_fail = 0
            self._last_ok = time.monotonic()

            # Age at the moment the pump publishes it. Together with the
            # consumer's age-at-read this splits the delay into "the pump was
            # late" and "the consumer was busy" -- two different problems with
            # two different fixes, and indistinguishable from either number
            # alone.
            self._store_age_sum += (time.monotonic() - cap_t)
            self._store_age_max = max(self._store_age_max,
                                      time.monotonic() - cap_t)

            # One atomic store. The tuple is built first and published last,
            # so a reader never observes a partially-assembled frame.
            self._slot = (payload, cap_t, seq, time.monotonic(), flags)
            self._new.set()

    # ------------------------------------------------------------------ #
    #  Camera interface
    # ------------------------------------------------------------------ #
    def wait_new(self, timeout: float) -> None:
        """Sleep until the pump stores a frame, instead of polling.

        MEASURED, 2026-10-03: a consumer that wants every frame (the
        composed lock ladder) turned the capture loop's 1 ms poll into ~1000
        GIL acquisitions a second per camera, and the two detector workers in
        the same process lost a third of their rate to the convoy. Cleared
        BEFORE returning, so a frame stored after the clear is still seen by
        the next `read()` -- it compares sequence numbers, not the event.
        """
        if self._new.wait(timeout):
            self._new.clear()

    def read(self) -> Tuple[Optional[np.ndarray], FrameMeta]:
        slot = self._slot          # one atomic load; see __init__
        meta = FrameMeta(frame_index=self._idx, width=self._w, height=self._h,
                         source_epoch=self._source_epoch)
        if slot is None or self._stop.is_set():   # a closed source serves nothing
            meta.fresh = False
            return None, meta

        payload, cap_t, seq, store_t, flags = slot
        meta.driver_sequence = seq
        meta.driver_flags = flags
        meta.timestamp_clock = (
            'monotonic' if (flags & V4L2_BUF_FLAG_TIMESTAMP_MASK)
            == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC else 'unknown')
        meta.timestamp_event = stamp_source(flags)
        if seq == self._served:
            # Asked faster than the camera produces. Returning the same frame
            # again would make it look like a new observation to every
            # freshness gate downstream -- `is_new_frame`, the stable-frame
            # counter, the fire gate. `fresh=False` is the honest answer.
            meta.fresh = False
            meta.stamp_monotonic = cap_t
            meta.stamp_store = store_t
            return None, meta

        if (flags & V4L2_BUF_FLAG_ERROR
                or meta.timestamp_clock != 'monotonic'):
            # DQBUF may succeed while the driver marks the data damaged.
            # A decoder succeeding does not make those pixels an observation.
            # A timestamp from another/unknown clock likewise cannot be
            # converted with the monotonic offset below. Health/reopen checks
            # run later; refusal belongs here, before a consumer gets pixels.
            # Consume it once; the next valid frame resumes the same stream.
            self._served = seq
            self._decode_fail += 1
            meta.fresh = False
            return None, meta

        frame = self._decoder(payload)
        if frame is None:
            # Counted: a source that never decodes is not healthy (vl_7 M4).
            self._decode_fail += 1
            meta.fresh = False
            return None, meta
        self._decode_fail = 0

        self._served = seq
        self._idx += 1
        meta.fresh = True
        # The kernel's capture time, not now(). Everything downstream that
        # reasons about age is only as honest as this field.
        meta.stamp_monotonic = cap_t
        meta.stamp_wall = time.time() - (time.monotonic() - cap_t)
        # When the PUMP published this frame. Diagnostic only, and it is the
        # measurement that separates "the pump was late" from "the consumer
        # was busy" -- two problems with different fixes that look identical
        # in the single age number, and cost two wrong hypotheses before it
        # existed.
        meta.stamp_store = store_t
        if self._fourcc == 'MJPG':
            meta.jpeg = payload
        return frame, meta

    def decoder(self):
        """The decode for the granted format. One channel when `mono`."""
        return {'MJPG': self._decode_mjpeg, 'YUYV': self._decode_yuyv,
                'GREY': self._decode_grey}[self._fourcc]

    def _decode_mjpeg(self, payload: bytes):
        # Grey skips the chroma planes and the colour conversion inside the
        # JPEG decoder, and the BGR-to-grey flow would otherwise do after it.
        return cv2.imdecode(np.frombuffer(payload, np.uint8),
                            cv2.IMREAD_GRAYSCALE if self._mono else cv2.IMREAD_COLOR)

    def _decode_grey(self, payload: bytes):
        stride = self._bytesperline or self._w
        if len(payload) < (self._h - 1) * stride + self._w:
            return None
        # A copy: the buffer goes back to the driver, and the rows lose their
        # padding on the way.
        grey = np.ascontiguousarray(np.ndarray(
            (self._h, self._w), dtype=np.uint8, buffer=payload, strides=(stride, 1)))
        return grey if self._mono else cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR)

    def _decode_yuyv(self, payload: bytes):
        row = self._w * 2
        stride = self._bytesperline or row
        # No need to read padding after the final row, but every pixel in
        # that row must exist. A truncated payload is not a smaller image.
        if len(payload) < (self._h - 1) * stride + row:
            return None
        pixels = np.ndarray((self._h, self._w, 2), dtype=np.uint8,
                            buffer=payload, strides=(stride, 2, 1))
        if self._mono:
            return np.ascontiguousarray(pixels[:, :, 0])    # the luma plane
        return cv2.cvtColor(pixels, cv2.COLOR_YUV2BGR_YUYV)

    def is_healthy(self) -> bool:
        # A non-monotonic clock is a fault, not a warning (issue #34). Every
        # frame age is `time.monotonic() - cap_t`; on any other clock that is a
        # plausible, meaningless number. read() refuses each such buffer
        # immediately; this health fault also drives the reopen policy.
        return (not self._stop.is_set()
                and self._clock_monotonic is not False
                and self._consec_fail < 30
                and getattr(self, '_decode_fail', 0) < 30
                and (time.monotonic() - self._last_ok) < 2.0)

    @property
    def stamp_source(self) -> Optional[str]:
        """'eof' | 'soe' | 'unknown' once a buffer has arrived, else None."""
        return self._stamp_source

    def info(self) -> dict:
        return {
            'name': self.name,
            'source_kind': self.source_kind,
            'width': self._w,
            'height': self._h,
            'fps': self._fps,
            'frame_id': self._frame_id,
            'device': self._device,
            'source_epoch': self._source_epoch,
            'fourcc': self._fourcc,
            'mono': self._mono,
            'buffers': self._nbuf,
            'captured': self._captured,
            'dropped_by_driver': self._dropped_by_driver,
            'skipped_to_newest': self._skipped,
            # NaN before the first frame: there is no age yet (vl_7 M7).
            'store_age_ms': (1000.0 * self._store_age_sum / self._captured
                             if self._captured else float('nan')),
            'store_age_max_ms': (1000.0 * self._store_age_max
                                 if self._captured else float('nan')),
            'stamp_source': self._stamp_source,
            'clock_monotonic': self._clock_monotonic,
            'controls': dict(getattr(self, 'controls', {})),
        }

    def close(self) -> None:
        # Idempotent: a second close would close whatever reused the number
        # (vl_7 M6). STREAMOFF first, which wakes a pump blocked in DQBUF;
        # the buffers are unmapped only once it has stopped (M5).
        if getattr(self, '_fd', None) is None:
            return
        self._stop.set()
        try:
            t = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
            fcntl.ioctl(self._fd, VIDIOC_STREAMOFF, t)
        except OSError:
            pass
        if self._pump.is_alive():
            self._pump.join(timeout=1.0)
        if self._pump.is_alive():
            # Still inside an ioctl on these buffers: leaking them is safe,
            # unmapping them under it is not.
            return
        for m in getattr(self, '_maps', []):
            try:
                m.close()
            except Exception:
                pass
        try:
            os.close(self._fd)
        except OSError:
            pass
        self._fd = None
