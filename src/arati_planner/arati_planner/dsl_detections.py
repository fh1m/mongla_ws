"""What the cameras see: detected(), wait_for(), where(), outline().

Mixed into `AratiMission` (arati_dsl.py), which owns the client, the
node and the caches these methods read.
"""
from __future__ import annotations

import math
import time as _time

import rclpy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from arati_interfaces.msg import DetectionFrame
from arati_vision.detection.stream import StreamGate
from arati_vision.stamps import capture_monotonic

from .model_context import ClassRef

from .dsl_support import _DetView, _eval_where, _outline_view, _parse_detections, _pick_outline


class Where(str):
    """The answer of `where()`: a side of the picture, and what the run remembers."""
    name, known, told, mark, pictures = '', False, False, '', 0
    range_m = bearing_deg = sure_m = ago_s = board_m = board_deg = math.nan

    def __repr__(self) -> str:
        side = {'unknown': 'not in the picture'}.get(str(self), f'{self!s} of the picture' if self != 'center' else 'in the middle of the picture')
        out = f'{self.name}: {side}'
        if self.known:
            out += (f'; {self.range_m:.1f} m, {abs(self.bearing_deg):.0f} degrees to the {"right" if self.bearing_deg >= 0 else "left"}, '
                    f'+/- {self.sure_m:.1f} m, seen {self.ago_s:.0f} s ago in {self.pictures} pictures' + (f', {self.mark}' if self.mark else ''))
        elif self.told:
            out += (f'; never seen; by the map {self.range_m:.1f} m, {abs(self.bearing_deg):.0f} degrees to the '
                    f'{"right" if self.bearing_deg >= 0 else "left"}, +/- {self.sure_m:.1f} m')
        else:
            out += '; nothing remembered of its place'
        if math.isfinite(self.board_m):
            out += f'; the board: {self.board_m:.1f} m, {abs(self.board_deg):.0f} {"right" if self.board_deg >= 0 else "left"}'
        return out


class SeeMixin:
    def _wait_detector_warm(self, camera: str, timeout: float | None = None) -> bool:
        """Block until the detector for `camera` is PRODUCING /detections frames.

        Gates on the detector being ALIVE (publishing any frame -- the detector
        emits a frame every inference tick, empty or not), NOT on the target being
        visible. So a just-switched / cold detector is given time to warm up before
        a vision verb's acquire clock starts, while a genuine "target simply absent"
        search is NOT delayed: a warm detector is already publishing empty frames,
        so this returns on the first pump. Returns True once producing, False on
        timeout (detector never came alive -- caller proceeds + likely falls back).
        """
        budget = self._DETECTOR_WARMUP_S if timeout is None else float(timeout)
        self._subscribe_detections(camera)
        deadline = _time.monotonic() + max(budget, 0.0)
        while _time.monotonic() < deadline:
            self._pump_detections(camera)
            entry = self._det_cache.get(camera)
            if entry is not None and (_time.monotonic() - entry[0]) <= self._DETECTOR_FRESH_S:
                return True
        return False

    def _subscribe_detections(self, camera: str) -> None:
        """Subscribe a camera's /detections + /camera_info (idempotent)."""
        if camera in self._det_subs:
            return
        node = self.client.node
        self.__dict__.setdefault('_det_streams', {}).setdefault(camera, StreamGate())
        self._subscribe_heading_history(node)
        # Match VisionState's QoS so we connect to the same publishers.
        qos = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
        ns = f'/arati/vision/{camera}'
        self._det_subs[camera] = node.create_subscription(
            DetectionFrame, f'{ns}/detections',
            lambda msg, cam=camera: self._on_detections(cam, msg), qos)
        self._info_subs[camera] = node.create_subscription(
            CameraInfo, f'{ns}/camera_info',
            lambda msg, cam=camera: self._on_info(cam, msg), qos)

    def _subscribe_heading_history(self, node) -> None:
        """Keep the hull's yaw by CAPTURE stamp, so a detection's bearing can
        use the heading of its own frame (issue #37). Idempotent."""
        if getattr(self, '_state_sub', None) is not None:
            return
        try:
            from arati_interfaces.msg import AratiState
        except ImportError:                       # an unbuilt workspace
            return
        from collections import deque
        self._yaw_hist = deque(maxlen=400)        # ~20 s at the 20 Hz state
        self._state_sub = node.create_subscription(
            AratiState, '/arati/state', self._on_state_yaw, 10)
        from std_msgs.msg import Float32
        self._held_sub = node.create_subscription(Float32, '/arati/held_heading', self._on_held_heading, 10)

    def _on_held_heading(self, msg) -> None:
        self._held_yaw = float(msg.data)

    def _on_state_yaw(self, msg) -> None:
        y = float(msg.yaw_deg)
        st = msg.header.stamp
        t = float(st.sec) + float(st.nanosec) * 1e-9
        if t > 0.0:
            self._yaw_hist.append((t, y if math.isfinite(y) else None))

    def _turned_since(self, camera: str) -> float:
        """Degrees the hull has turned since `camera`'s newest frame was
        captured, or 0.0 when either end is unknown (then nothing changes)."""
        hist = list(getattr(self, '_yaw_hist', ()) or ())
        cap = self.__dict__.get('_det_capture', {}).get(camera)
        if not hist or not cap:
            return 0.0
        t_cap = float(cap[0]) + float(cap[1]) * 1e-9
        hist.sort(key=lambda h: h[0])
        before = [y for t, y in hist if t <= t_cap]
        if not before or before[-1] is None or hist[-1][1] is None:
            return 0.0
        return ((hist[-1][1] - before[-1] + 180.0) % 360.0) - 180.0

    def _on_detections(self, camera: str, msg) -> None:
        now, why = capture_monotonic(getattr(msg, 'header', None))
        if why:
            warned = self.__dict__.setdefault('_det_clock_warned', set())
            if camera not in warned:
                warned.add(camera)
                self.log.warning(f'[DSL  ] {camera}: refusing detection capture clock: {why}')
            return
        gate = self.__dict__.setdefault('_det_streams', {}).setdefault(camera, StreamGate())
        decision = gate.check(msg)
        if not decision.accepted:
            return
        if decision.changed or not decision.observed:
            for name in ('_det_cache', '_det_seen', '_det_capture', '_det_models', '_contours'):
                self.__dict__.setdefault(name, {}).pop(camera, None)
            self._det_warm.discard(camera)
        if not decision.observed:
            return
        self.__dict__.setdefault('_det_models', {})[camera] = (
            tuple(x for x in gate.model_identity.split(',') if x), gate.identity[1])
        # Copy the accepted observation to the mission's plain Python cache.
        records = _parse_detections(msg)
        self._det_cache[camera] = (now, records)        # latest frame: where() reads this
        # The frame's CAPTURE stamp, so a fix computed from it can say when it
        # was true (the filter applies it there with `retrodict:=true`).
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        if stamp is not None:
            caps = self.__dict__.setdefault('_det_capture', {})
            caps[camera] = (int(stamp.sec), int(stamp.nanosec))
        seen = self._det_seen.setdefault(camera, {})    # per-class last-seen: detected() reads this
        for rec in records:
            seen[rec[0]] = now                          # rec[0] = lowercased class
        self._det_warm.add(camera)
        if stamp is not None:
            for told in self.__dict__.get('_det_told', {}).get(camera, ()):
                told(int(stamp.sec) + 1e-9 * int(stamp.nanosec), records)

    def tell_detections(self, camera: str, told) -> None:
        """Call `told(capture time, records)` with every picture from now on, during a move too.

        A query reads the newest picture only, and a leg in progress asks nothing.
        """
        self._subscribe_detections(camera)
        self.__dict__.setdefault('_det_told', {}).setdefault(camera, []).append(told)

    def stop_telling(self, camera: str, told) -> None:
        self._det_told[camera].remove(told)

    def _on_info(self, camera: str, msg) -> None:
        if msg.width and msg.height:
            self._img_size[camera] = (float(msg.width), float(msg.height))
            k = [float(x) for x in msg.k]
            # A zeroed K is what CameraInfo carries before a calibration loads:
            # present is not usable, so only a positive focal is kept.
            if len(k) >= 9 and k[0] > 0.0 and k[4] > 0.0:
                self._cam_k[camera] = (k[0], k[4], k[2], k[5])
                # The lens travels with K (issue #24): every metric path below
                # removes it before the port model.
                self.__dict__.setdefault('_cam_d', {})[camera] = tuple(
                    float(x) for x in (msg.d or ()))

    def _resume_default_detector(self, camera: str) -> None:
        """Resume the default camera's detector, once, at first use.

        Why this is not inside the query. Every query funnels through
        `_pump_detections`, and none of them reached `_activate_camera` -- only
        `use_camera` and the vision verbs did. So against a launch that starts
        both detectors paused (which is the correct default: two live models
        alternate on one Hailo at 37.5 Hz per pair against 95.3 Hz for one),
        `while not arati.detected('gate')` polls a detector that will never
        infer: an empty cache, forever, no error and no timeout.

        And why the settle is shorter than the recency window. Finding the
        detector means waiting for DDS discovery, and the wait happens INSIDE
        the caller's query. At 1.5 s it made `detected(stale_after=1.0)` --
        "seen within the last second" -- meaningless: frames that arrived just
        before the call aged out DURING it, and `wait_for('red_pipe',
        timeout=3.0)` returned False against five frames published moments
        earlier. `_DISCOVERY_SETTLE_S` must stay well under the 1.0 s default
        `stale_after`, and it is paid at most ONCE PER CAMERA -- a repeat probe
        cannot learn anything new inside one mission, and paying it per query
        would make a `while not detected(...)` search crawl.

        Best-effort by construction: no detector on the graph (a pure-control
        mission, a bag replay) means there is nothing to resume, and the
        mission proceeds exactly as it did before.
        """
        if self._live_camera is not None or camera in self._resume_probed:
            return
        # Frames already in hand beat any graph probe: a cache entry for this
        # camera IS the detector, alive and publishing. Skipping here keeps the
        # settle out of every query after the first frame lands -- which is
        # what stops it eating the recency window a later query measures.
        if self._det_cache.get(camera) is not None:
            self._resume_probed.add(camera)
            return
        self._resume_probed.add(camera)             # once per camera, win or lose
        if self._detector_present(camera, settle=self._DISCOVERY_SETTLE_S):
            self._activate_camera(camera)

    def _pump_detections(self, camera: str, until: float | None = None) -> None:
        """Spin the node until a /detections frame newer than now arrives.

        The detector publishes every frame, so a live pipeline lands a fresh
        frame within one frame period; a stalled or just-subscribed pipeline
        times out and the caller reads no (or stale) data -> correctly absent.
        """
        # BEFORE the timing reference below: see `_resume_default_detector`.
        self._resume_default_detector(camera)
        node = self.client.node
        start = _time.monotonic()
        budget = self._PUMP_WARM_S if camera in self._det_warm else self._PUMP_COLD_S
        deadline = start + budget if until is None else min(start + budget, until)
        while _time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=self._PUMP_SLICE_S)
            entry = self._det_cache.get(camera)
            if entry is not None and entry[0] >= start:
                return   # a frame stamped after we started -> cache is current

    def _records(self, camera: str, stale_after: float) -> list:
        """Latest-frame detection records for `camera`, or [] when stale/absent.

        Used by where()/where_offset() -- bearing must reflect the CURRENT frame.
        detected()/wait_for() use _present() instead (per-class recency window).
        """
        entry = self._det_cache.get(camera)
        if entry is None:
            return []
        stamp, records = entry
        if _time.monotonic() - stamp > stale_after:
            return []
        return records

    def _present(self, camera: str, needle: str, within: float) -> bool:
        """True iff `needle` was seen on `camera` within the last `within` s.

        Flicker-tolerant: a class that drops from individual raw frames (low
        FPS, motion blur) still counts as present until `within` elapses since
        its last sighting -- so a `while not detected()` search reacquires the
        instant the target reappears instead of chasing per-frame dropouts.
        """
        n    = str(needle).strip().lower()
        last = self._det_seen.get(camera, {}).get(n)
        return last is not None and (_time.monotonic() - last) <= within

    def _seen_since(self, camera: str, needle: str, t: float) -> bool:
        """True iff `needle` was seen on `camera` in a frame that arrived at/after `t`.

        PURE cache read (no pump) -- the caller's own spin refreshes `_det_seen`.
        Used by the vision-verb fallback interrupt: keying on "seen AFTER the search
        began" makes a stale pre-loss sighting unable to trip it, so the interrupt
        fires only on a genuine reacquisition mid-search.
        """
        last = self._det_seen.get(camera, {}).get(str(needle).strip().lower())
        return last is not None and last >= t

    def detected(self, target_class, *,
                 camera: str | None = None,
                 stale_after: float = 1.0) -> bool:
        """Was `target_class` seen within the last `stale_after` s on `camera`?

        A recency check: it pumps the detection stream so the cache is current,
        then returns True iff the class was seen within the `stale_after` window
        (per-class last-seen, NOT just the single latest frame -- so it tolerates
        the per-frame flicker raw `/detections` shows at low FPS). Use it to
        branch (``if``) or to drive a moving search (``while``):

            # branch once on what is currently visible
            if arati.detected('gate'):
                arati.vision.align('gate', yaw=0, lat=0)

            # search WHILE MOVING -- needs a loop (an `if` runs once!)
            while not arati.detected('red_pipe'):
                arati.move_left(2)
            arati.move_forward(3)

        To wait for a target while holding station, prefer ``wait_for`` (one
        call, no busy-loop). Works inside a vision ``fallback`` too -- the
        search re-enters the verb the moment the target reappears.

        Parameters
        ----------
        target_class : str | ClassRef
            Class name (``'gate'``) or a ``arati.models.<m>.<c>`` handle.
        camera : str | None
            Camera to query. Defaults to ``arati.camera``.
        stale_after : float
            Recency window: the class counts as present until this many seconds
            after its last sighting (bridges per-frame flicker). A class not seen
            for longer than this counts as absent. Lower it where you need the
            False edge to be prompt (e.g. gating an irreversible fire/drop).
        """
        if isinstance(target_class, ClassRef):
            target_class = target_class.class_name
        cam = camera or self.camera
        self._subscribe_detections(cam)
        self._pump_detections(cam)
        return self._present(cam, target_class, stale_after)

    def can_see(self, camera: str | None = None, *, timeout: float = 1.0):
        """Can `camera` see at all? `'ok'`, a blind reason, or None if unknown.

        Blind reasons: `'covered'`, `'washout'`, `'glare'`, `'frozen'`. Use it
        to tell "the target is not there" from "the camera cannot show it":

            while not arati.detected('gate'):
                if arati.can_see() not in ('ok', None):
                    break          # searching blind wastes the whole budget
                arati.yaw_right(20)

        `'ok'` means none of those faults, not a good image. Defocus and mild
        fog are NOT detectable from the image alone without firing on ordinary
        murky footage -- measured on the real 2025 archive, see seeing.py.
        None = the detector has not published (paused camera, not running).
        """
        import time as _t
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
        from std_msgs.msg import String
        cam = camera or self.camera
        node = self.client.node
        subs = self.__dict__.setdefault('_seeing_subs', {})
        vals = self.__dict__.setdefault('_seeing_vals', {})
        if cam not in subs:
            def _keep(msg, cam=cam):
                vals[cam] = str(msg.data)
            latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                                 durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            subs[cam] = node.create_subscription(
                String, f'/arati/vision/{cam}/seeing', _keep, latched)
        deadline = _t.monotonic() + float(timeout)
        while cam not in vals and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        rclpy.spin_once(node, timeout_sec=0.0)
        return vals.get(cam)

    def wait_for(self, target_class, *,
                 timeout: float = 10.0,
                 camera: str | None = None,
                 stale_after: float = 1.0) -> bool:
        """Block until `target_class` is seen on `camera`, or `timeout` elapses.

        The loop-free way to (re)acquire a target while stationary -- returns
        True the moment it appears, False if `timeout` passes first. Each poll
        pumps the stream, so this keeps the cache fresh without a busy-loop::

            if arati.wait_for('gate', timeout=8):
                arati.vision.align('gate', yaw=0, lat=0)
            else:
                sweep_yaw(arati, should_stop)   # your fallback; never showed up

        For a search that should KEEP MOVING while looking, use a
        ``while not arati.detected(...): <small move>`` loop instead.
        """
        if isinstance(target_class, ClassRef):
            target_class = target_class.class_name
        cam = camera or self.camera
        self._subscribe_detections(cam)
        deadline = _time.monotonic() + max(float(timeout), 0.0)
        while _time.monotonic() < deadline:
            self._pump_detections(cam, until=deadline)
            # A detection counts only inside the window asked for (issue #309).
            if _time.monotonic() > deadline:
                return False
            if self._present(cam, target_class, stale_after):
                return True
        return False

    def where(self, target_class, *,
              camera: str | None = None,
              stale_after: float = 1.0,
              band: float = 0.15) -> 'Where':
        """Where `target_class` is: 'left' | 'center' | 'right' in the picture now, or 'unknown'; and all the run remembers of it.

        A string, so it branches as it always did::

            if arati.where('gate') == 'left':
                arati.yaw_left(20)

        with what is known besides, also of a thing out of the picture (nan or None when nothing is)::

            flare = arati.where('flare_red')
            if flare.known and flare.range_m < 5:
                arati.go_to_seen('flare_red', axes='turn')
            print(flare)      # flare_red 4.2 m, 12 degrees to the left, +/- 0.2 m, seen 6 s ago; the board: 4.3 m, 11 left

        `range_m` and `bearing_deg` (right is positive) are from the middle of the hull as it points now, `sure_m` how well the
        place is known, `ago_s` since it was last seen, `pictures` how many show it, `board_m` where the board itself keeps it.
        `told`: never seen, and the place is the one given on the pool's map.
        Each call is a line in the log. `band` is half the width of 'center', as a share of the picture.
        """
        label, _ = self._where_eval(target_class, camera, stale_after, band)
        out = Where(label)
        out.name = str(getattr(target_class, 'class_name', target_class)).strip().lower()
        # Nothing is waited for: a side read a second ago is a wrong one. The map is followed from `mission_reset` on.
        known = self.around(out.name, marked=None, timeout=0.0) if self.around_now() else []
        if known:
            it = min(known, key=lambda t: t.ago_s) if label != 'unknown' else known[0]
            out.known, out.range_m, out.bearing_deg = True, it.range_m, it.bearing_deg
            out.sure_m, out.ago_s, out.pictures, out.mark = it.sd_m, it.ago_s, it.hits, it.mark
        else:                               # never seen: where the pool's map says it stands
            for it in (self.told(out.name) if self.around_now() else [])[:1]:
                out.told, out.range_m, out.bearing_deg, out.sure_m = True, it.range_m, it.bearing_deg, it.sd_m
        kept = (self.around_now() or {}).get('board', {}).get(out.name)
        if kept:
            out.board_m, out.board_deg = math.hypot(*kept[:2]), math.degrees(math.atan2(kept[1], kept[0]))
        self.log.info(f'[WHERE] {out!r}')
        return out

    def side_on(self, symbol: str, *, structure: str = 'gate',
                camera: str | None = None, stale_after: float = 1.0,
                use_outline: bool = False) -> str:
        """Which side OF THE STRUCTURE the symbol is on: left/right/centre.

        Not `where()`, and the difference decides the gate. `where()` answers
        "left or right of the FRAME", which is where the camera is pointing.
        The gate's divider is a property of the gate, so a hull sitting off to
        one side reads a correctly-placed placard as the wrong side and flies
        under the wrong half -- with the detector, the pose and the control loop
        all working. This measures against the structure's own midline, so it
        survives being off-axis::

            if arati.side_on('rescue') == 'left':
                arati.move_left(1.2)
            arati.vision.move('gate', fwd=None)      # pass through

        Returns ``'unknown'`` when the structure is not visible or the symbol
        is not on it -- two states a mission branches differently on, so check
        `detected(structure)` to tell them apart. Geometry comes from the
        structure and identity from the symbol, never the reverse: a placard is
        occluded from oblique angles and makes a poor geometric object.
        """
        cam = self._resolve_camera(camera) if hasattr(self, '_resolve_camera') \
            else (camera or self.camera)
        self._pump_detections(cam)
        records = self._records(cam, stale_after)
        if not records:
            return 'unknown'
        from arati_vision.identity import identify, pick_structure

        dets = [_DetView(r) for r in records]
        struct = pick_structure(dets, structure)
        if struct is None:
            return 'unknown'
        want = str(symbol).strip().lower()
        symbols = [d for d in dets if d.class_name == want]
        if use_outline:
            # OPT-IN: the symbol's segmentation OUTLINE (contours topic) instead
            # of its box -- its visible pixels decide overlap and side, which a
            # half-occluded placard's box cannot. Falls back to boxes silently
            # when no outline is available (box model, contours off).
            o = self.outline(want, camera=cam, stale_after=stale_after)
            view = _outline_view(o) if o is not None else None
            if view is not None:
                symbols = [view]
        got = identify(struct, symbols)
        return got.side if got.label else 'unknown'

    def where_offset(self, target_class, *,
                     camera: str | None = None,
                     stale_after: float = 1.0):
        """Signed normalized horizontal offset [-1,+1] of `target_class`.

        Negative = left of centre, positive = right; ``None`` when not visible
        or image width unknown. The continuous companion to ``where``.
        """
        _, offset = self._where_eval(target_class, camera, stale_after, 0.0)
        return offset

    def _where_eval(self, target_class, camera, stale_after, band) -> tuple:
        if isinstance(target_class, ClassRef):
            target_class = target_class.class_name
        cam = camera or self.camera
        self._subscribe_detections(cam)
        self._pump_detections(cam)
        width = self._img_size.get(cam, (0.0, 0.0))[0]
        return _eval_where(self._records(cam, stale_after),
                           target_class, width, band)

    def outline(self, target_class, *, camera: str | None = None,
                stale_after: float = 1.0, timeout: float = 1.0):
        """The largest outline of `target_class` in the latest contours frame, or None.

        Returns `Outline(class_name, score, angle_deg, area_px, points)`, `points`
        a list of (x, y) image pixels. A box model gives 4 corners, a segmentation
        model the mask outline -- same call either way. `angle_deg` is the
        oriented-box angle (a path marker's direction). Needs the detector's
        `publish_contours` on (`contours:=true`, the vehicle launch default).
        """
        import time as _t
        from arati_interfaces.msg import TargetContours
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        if isinstance(target_class, ClassRef):
            target_class = target_class.class_name
        cam = camera or self.camera
        self._subscribe_detections(cam)
        subs = self.__dict__.setdefault('_contour_subs', {})
        frames = self.__dict__.setdefault('_contours', {})
        node = self.client.node
        if cam not in subs:
            stream = StreamGate()
            def _keep(msg, c=cam):
                primary = self._det_streams.get(c)
                if (primary is None or (msg.producer_id, msg.generation) != primary.identity
                        or msg.model_identity != primary.model_identity):
                    return
                captured, why = capture_monotonic(msg.header)
                if why or not stream.check(msg).accepted:
                    return
                frames[c] = (captured, msg)
            subs[cam] = node.create_subscription(
                TargetContours, f'/arati/vision/{cam}/contours', _keep,
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        deadline = _t.monotonic() + float(timeout)
        rclpy.spin_once(node, timeout_sec=0.0)
        while cam not in frames and _t.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        entry = frames.get(cam)
        if entry is None or _t.monotonic() - entry[0] > float(stale_after):
            return None
        return _pick_outline(entry[1], str(target_class))
