"""DetectorNode, part 1 of 4: parameters, model loading, and live parameter changes.

A model swap on the day is one `set_model`; everything that swap touches is here.
"""
import threading
import os
from typing import List, Optional
from arati_vision.detection.factory   import make_detector
from .detector_params import CONF, NMS_FLOOR, _model_stem, _parse_model_conf, _split_active
from arati_runtime.tether import changes



# What the callback below applies. Any other name is refused: rclpy
# reports success for every declared parameter, and imgsz, range_crop or
# a model path set live used to print "successful" and change nothing.
LIVE_PARAMS = ('active_model', 'assoc_conf', 'classes', 'conf', 'masks',
                'max_det', 'model_conf', 'nms_floor', 'nms_iou', 'paused')

class DetectorSetupMixin:
    # Held while the primary and its secondaries are swapped, and while the
    # worker reads them, so one frame never mixes two models' pairs. Class
    # level, so a node built without __init__ (the tests) has one too.
    _swap_lock = threading.Lock()
    """Methods of `DetectorNode`; see `detector_node.py` for the node."""

    def _declare_parameters(self) -> None:
        """Every ROS parameter this node reads, with its default.

        One place to look for a knob; values are read in __init__.
        """
        self.declare_parameter('camera',              'laptop')
        self.declare_parameter('image_topic',         '')
        self.declare_parameter('model_path',          'yolov11n')
        self.declare_parameter('models',              '')     # CSV name=stem pairs
        self.declare_parameter('active_model',        '')     # registry key to start with
        self.declare_parameter('device',              'auto')
        self.declare_parameter('half',                True)   # fp16: ~half the VRAM; coerced off on non-CUDA (yolo.py)
        self.declare_parameter('conf',                CONF)
        # BYTE association floor: boxes from here up to `conf` go out on
        # `candidates` only (the tracker and the lock ladder), never on
        # `detections`, so nothing that steers can act on one. 0.0 = OFF, and
        # off is byte-for-byte the previous behaviour. Off for a bare node;
        # the vehicle launch turns it on (vision_pi.launch.py `assoc_conf`,
        # measured-bars section 72).
        #
        # Measured on real footage, publish floor the ONLY variable: presence on
        # hard clips 8.3 -> 34.8 %, and NO change on clips already at 100 %. The
        # low-score boxes are the occluded and motion-blurred ones (ByteTrack),
        # which is exactly the AUV case -- our own underwater score p50 is 0.258
        # against a shipped 0.25 floor, so we were discarding the median.
        self.declare_parameter('assoc_conf',          0.0)
        # Per-model confidence overrides: CSV 'name=conf' (e.g.
        # 'torpedo_blood_hole=0.55,gate_sharks=0.35'). Applies on top of
        # the uniform `conf` above, targeting individual registry entries, and
        # PERSISTS across active_model switches (each detector holds its own
        # threshold). Empty = every model uses `conf`. Live-tunable.
        self.declare_parameter('model_conf',          '')
        self.declare_parameter('iou',                 0.5)
        # The NMS of a Hailo detection graph, live. `nms_floor` is the lowest
        # score the runtime returns (`conf` filters above it); `nms_iou` is the
        # overlap above which two boxes of one class are one object, and 0.0
        # leaves the value the graph was compiled with. Changing either
        # configures the model again: about 85 ms without frames
        # (measured-bars 79). `iou` above is the .pt backend's, read at
        # construction; it is not sent to a HEF, because its default differs
        # from the compiled 0.70 and would change every graph unasked.
        self.declare_parameter('nms_floor',           NMS_FLOOR)
        self.declare_parameter('nms_iou',             0.0)
        self.declare_parameter('imgsz',               640)
        self.declare_parameter('max_det',             100)   # post-NMS cap (live-tunable)
        self.declare_parameter('classes',             '')     # empty: every class the model emits
        # Outlines are EVIDENCE, and evidence should be switchable at the
        # pool rather than in a branch -- the same argument as `claw_required:
        # false` in the champions' configs. Measured cost at the counts a
        # mission produces: 0.075 ms for one box and 0.46 ms for three masks
        # against a ~10.5 ms frame, so this exists for an operator who wants
        # the topic gone, not because the cost forces a choice.
        self.declare_parameter('publish_contours',    True)
        # Mask decoding, live. Only a segmentation model can honour it; a box
        # detector has no masks and says so rather than accepting silently.
        self.declare_parameter('masks',               True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('debug_image_hz',      5.0)
        self.declare_parameter('alignment_deadband',  0.05)
        self.declare_parameter('paused',              False)
        # On by default, with a fallback, because "off" and "on" both have a
        # silent failure mode and only one of them is recoverable.
        #
        # Direct feed is the arrangement the vehicle runs: the camera in this
        # process hands frames over by reference. Defaulting it OFF meant the
        # composed launcher had to remember to switch it on, and forgetting
        # left the detector subscribing AND being fed -- the same picture
        # decoded and inferred twice, with the slower copy winning half the
        # time.
        #
        # Defaulting it ON has the opposite risk: a STANDALONE `detector_node`
        # (vision.launch.py, replay) has no camera in its
        # process, so it would sit forever receiving nothing, silently. That
        # is the exact class of bug this round has been removing.
        #
        # So it is on, and it SELF-CORRECTS: if no frame arrives by reference
        # within `_DIRECT_FALLBACK_S`, the node subscribes to the topic and
        # says so loudly. A misconfiguration costs one warning and two
        # seconds, never a dead detector.
        self.declare_parameter('direct_feed',         True)
        # Range crop. Feed the detector a centre crop while the target is far,
        # so it occupies more of the 640x640 the chip sees. Measured on real
        # labelled data: recall at 4x the training distance goes 65.9 % ->
        # 100 %, and at 6.7x, 20.2 % -> 67.4 %. It releases automatically on
        # approach because a fixed crop LOSES close targets (69 % at 1x).
        # `imgsz` cannot do this on the Hailo -- it is baked into the HEF.
        # Off until it is measured on the vehicle's own approach: the numbers
        # above are an offline approach simulated on one dataset, and while
        # active it halves the field of view a search needs.
        self.declare_parameter('range_crop',          False)
        # SAUVC's bump flares are 16 mm wide, so a model has a box on one within
        # about 0.9 m. While `classes` names a flare, the forward camera's picture is
        # also searched for thin upright poles, which finds one at 3 m and more
        # (detection/flares.py, measured-bars section 159).
        self.declare_parameter('find_flares',         True)
        self.declare_parameter('medium',              'water')     # what the lens looks into: it places a flare's foot

    # ------------------------------------------------------------------ #
    #  Running more than one model on the same frame
    # ------------------------------------------------------------------ #
    def _set_extra(self, names) -> List[str]:
        """Resolve the SECONDARY models -- the ones run beside the primary.

        Why a secondary list and not a plural `self._det`. Everything that
        makes a model "the" model -- the class allowlist, `vision_info`, the
        alignment line, the debug overlay's model tag -- is written against a
        single active detector in eighteen places. Pluralising that would turn
        a wiring change into a rewrite of the node's identity handling, and
        every one of those eighteen would then have to decide what "the model"
        means when there are two. The primary keeps its meaning; the extras
        only contribute detections.

        A key that does not resolve is dropped with a LOUD error rather than
        refused, for the same reason the registry tolerates a model whose
        weights are missing: losing the second model must not cost the run.
        """
        self._extra = []
        self._extra_names = []
        for name in names:
            key = self._resolve_model_key(name)
            if key is None or self._registry.get(key) is None:
                self.get_logger().error(
                    f"[DET  ] active_model names {name!r} as a second model "
                    f"and it is not loaded -- running without it. keys="
                    f"{sorted(self._registry)}")
                continue
            if key == self._active_name:
                continue           # naming the primary twice is not two models
            self._extra.append(self._registry[key])
            self._extra_names.append(key)
        if self._extra_names:
            self.get_logger().warning(
                f"[DET  ] running {1 + len(self._extra_names)} models on every "
                f"frame: {self._active_name!r} + {self._extra_names}. The chip "
                f"runs one graph at a time and each handover costs ~4 ms, so "
                f"the frame rate is the SUM plus the swaps -- measured 37.5 Hz "
                f"per pair against 95 Hz for one. Deliberate, not free.")
        return self._extra_names

    def _merge_extra(self, frame, detections: list, extras=None) -> tuple:
        """Run each secondary model on the same frame and merge the results.

        Class IDS are reminted from labels when models are merged, and only
        then. Two models each number their own classes from zero, so
        `gate`(0) from one and `person`(0) from the other collide in-process --
        the debug palette gives them one colour and any consumer that keys on
        the integer merges two classes. `class_index` is the same label->id
        table the wire round-trip already uses, so the merged ids agree with
        what a subscriber will mint. The single-model path does not go through
        here and is byte-identical to before.
        """
        # `getattr`, not `self._extra`: a node built by a harness that
        # bypasses both init paths has no such attribute, and an AttributeError
        # here would surface as an inference failure rather than as itself.
        if extras is None:
            extras = getattr(self, '_extra', None)
        if not extras:
            return detections, []
        from .detection.messages import remint_class_ids
        out, low = list(detections), []
        for det in extras:
            # Caught here, not counted: the failure counter rebuilds the
            # PRIMARY detector, and a secondary model's fault must not tear
            # down a primary that just succeeded.
            try:
                got = det.infer(frame)
            except Exception as exc:                        # noqa: BLE001
                self.get_logger().warning(
                    f"[DET  ] secondary model failed on this frame: {exc!r}")
                continue
            # Each model's own acting bar: its BYTE boxes are association-only,
            # on `candidates`, never on `detections` (vl_8 F1).
            act = getattr(det, 'acting_conf', lambda: float('-inf'))()
            out.extend(d for d in got if d.score >= act)
            low.extend(d for d in got if d.score < act)
        both = remint_class_ids(out + low)
        return both[:len(out)], both[len(out):]

    def _load_single_model_async(self, *, model_path, device, conf, iou, imgsz, half, max_det, allowlist):
        """Background thread: load the detector, then go live. Node subscribes before this runs."""
        # Kept so a recovery can rebuild through THIS path rather than a second
        # copy of the construction that would drift from it.
        self._build_kwargs = dict(model_path=model_path, device=device,
                                  conf=conf, iou=iou, imgsz=imgsz, half=half,
                                  max_det=max_det, allowlist=allowlist)
        try:
            det = make_detector(
                model_path=model_path,
                device=device, conf=conf, iou=iou, imgsz=imgsz,
                half=half, max_det=max_det, class_allowlist=allowlist,
                logger=self.get_logger())
        except Exception as exc:
            # D16's twin, at init. Returning here left `self._det` None and
            # the infer loop then dropped every frame at `if det is None:
            # continue` -- silently, forever, while the node answered param
            # queries and logged "chip efficiency". Observed on the vehicle:
            # `Failed to open device file /dev/hailo0 with error 6` after a
            # restart race, and the stack looked healthy from every angle
            # except the detection rate.
            #
            # A node that has no model cannot detect anything, so it must not
            # keep claiming to be up. Exit and let a supervisor restart it --
            # which also resolves the common cause, a previous process still
            # holding the device.
            hook = getattr(self, '_init_failure_fn', None)
            if hook is not None:
                # Composed with another camera (detector_dual_node): the owner
                # decides. Killing the process here took a WORKING detector on
                # the other camera down with it (2026-10-03, on the vehicle:
                # forward gate_sharks.hef live, downward model missing its
                # .hef -> both gone).
                self.get_logger().fatal(f"[DET  ] detector init FAILED: {exc}")
                hook(self, exc)
                return
            self.get_logger().fatal(
                f"[DET  ] detector init FAILED: {exc}. EXITING: without a model "
                f"this node would drop every frame silently while looking "
                f"healthy. A supervisor restart also clears a device still "
                f"held by a previous process.")
            os._exit(2)
        self._apply_assoc_conf(det)
        with self._swap_lock:
            stopping = getattr(self, '_stopping', None)
            if stopping is not None and stopping.is_set():
                if hasattr(det, 'close'):
                    det.close()
                return
            # The filter and the model become live at the same boundary as
            # classes callbacks. Reading this before the lock could overwrite
            # an accepted late filter with the constructor's older one.
            pending = self._pending_allowlist
            if pending is not allowlist:
                det.update_allowlist(pending)
            # conf and max_det likewise: a callback accepted during the load
            # had no detector to reach and left only these (#554).
            pending_conf = getattr(self, '_pending_conf', None)
            if pending_conf is not None and pending_conf != conf:
                det.update_conf(pending_conf)
            pending_max = getattr(self, '_pending_max_det', None)
            if pending_max is not None and pending_max != max_det:
                det.update_max_det(pending_max)
            self._det = det
            self._model_epoch += 1
            if getattr(self, '_pending_model_conf', ''):
                self._apply_model_conf(self._pending_model_conf)
            self._publish_model_classes()
            self._publish_vision_info()
            self._publish_generation_reset()
        self.get_logger().info("[DET  ] model ready — inference active")

    def _apply_model_conf(self, value: str) -> None:
        """Apply per-model conf overrides (CSV 'name=conf') to the registry.

        Each named entry gets its own threshold, persisting across active_model
        switches (the override lives on the detector). In single-model mode a
        pair naming the loaded model (or its stem) applies to it. Unknown names
        are warned, not fatal -- a live-tuned param must never crash the node.
        """
        try:
            overrides = _parse_model_conf(value)
        except ValueError as exc:
            self.get_logger().error(f'[DET  ] {exc}: no per-model conf applied')
            return
        if not overrides:
            return
        for name, conf in overrides.items():
            det = None
            if self._registry:
                # Resolve by registry KEY or model STEM, mirroring the
                # active_model handler -- an aliased registry (models:=gate=stem)
                # must accept set_conf(model='<stem>') too, or the per-model conf
                # silently no-ops (the b155736 identity-bug class).
                key = self._resolve_model_key(name)
                det = self._registry[key] if key is not None else None
            elif self._det is not None and (
                    name == '' or _model_stem(name) == self._single_model_name):
                # Single-model launch: _active_name stays None, so match on the
                # loaded model's STEM instead (else a valid set_conf(model='<stem>')
                # silently drops -- the exact torpedo "run this model tight" case).
                det = self._det
            if det is None:
                self.get_logger().warning(
                    f"[DET  ] model_conf: {name!r} not in "
                    f"{sorted(self._registry) if self._registry else 'single-model'}")
                continue
            det.update_conf(conf)
            self.get_logger().info(f"[DET  ] model_conf {name!r} → {conf:.3f}")

    def _apply_assoc_conf(self, det) -> None:
        """Push the BYTE publish floor onto a freshly built detector.

        Called at EVERY construction site (registry, single, async) rather than
        once at startup: a model loaded later would otherwise silently keep the
        default floor, which is the shape of bug this package has shipped three
        times (device_path into **_, the unloaded YAML table, ros2 param set on
        a construction-time param).
        """
        a = float(self.get_parameter('assoc_conf').value)
        if a > 0.0 and hasattr(det, 'update_assoc_conf'):
            det.update_assoc_conf(a)
        self._apply_nms(det)
        # `masks` was read only by the live-set callback, so `masks: false`
        # in bringup.yaml left every segmentation model decoding masks.
        if hasattr(det, 'set_masks'):
            det.set_masks(bool(self.get_parameter('masks').value))

    def _apply_nms(self, det) -> None:
        """Push `nms_floor` / `nms_iou` onto a freshly built detector.

        Only when an operator moved one off its default, and only onto a
        detector that has an NMS to set; a refusal is logged with its reason,
        because a floor the launch asked for and did not get is a blind spot.
        """
        floor = float(self.get_parameter('nms_floor').value)
        iou = float(self.get_parameter('nms_iou').value)
        want_floor = None if abs(floor - NMS_FLOOR) < 1e-9 else floor
        want_iou = iou if iou > 0.0 else None
        if (want_floor is None and want_iou is None) \
                or not hasattr(det, 'update_nms'):
            return
        try:
            det.update_nms(floor=want_floor, iou=want_iou)
        except ValueError as exc:
            self.get_logger().error(f'[DET  ] NMS not applied: {exc}')

    def _set_nms_live(self, floor=None, iou=None) -> str:
        """Apply a live NMS change to every loaded model. '' or the refusal.

        All or nothing is not possible across models, so the first refusal is
        returned and the parameter is rejected; a mission then sees a failure
        instead of believing every model moved.
        """
        dets = (list(self._registry.values()) if self._registry
                else ([self._det] if self._det is not None else []))
        takers = [d for d in dets if hasattr(d, 'update_nms')]
        if not takers:
            return ('no loaded model has a Hailo NMS to set (a .pt model reads '
                    '`iou` at construction; relaunch to change it)')
        # Every model's own refusal first, so a rejected set moves none of
        # them (vl_9 M5). Only HailoRT refusing mid-apply can still leave the
        # earlier models changed, and that is said.
        for det in takers:
            why = det.nms_refusal(floor=floor, iou=iou) if hasattr(
                det, 'nms_refusal') else ''
            if why:
                return why
        for i, det in enumerate(takers):
            try:
                det.update_nms(floor=floor, iou=iou)
            except ValueError as exc:
                return (f'{exc} ({i} of {len(takers)} models already took it)'
                        if i else str(exc))
        return ''

    def _resolve_model_key(self, name: str) -> Optional[str]:
        """Map a set_model()/active_model argument to a registry key.

        Accepts EITHER the launch registry key (``arati.use('gate')`` with
        ``models:=gate=...``) OR the model stem (``set_model('gate_sharks')``
        / a ClassRef). Returns the key, or ``None`` if neither matches. Registry
        mode only (single-model handled separately).
        """
        if name in self._registry:
            return name
        return self._stem_to_key.get(_model_stem(name))

    LIVE_PARAMS = LIVE_PARAMS

    def _live_refusal(self, params) -> str:
        """Why this live set must be refused, decided before anything is
        applied; '' when nothing in it can be refused without a model."""
        for p in params:
            if p.name == 'active_model':
                name = str(p.value).strip()
                if not self._registry:
                    # Single-model launch: naming the loaded model is a no-op
                    # success (so ClassRef/use('<stem>') missions work); any
                    # other name is an actionable reject (no 'registry' word,
                    # so the DSL surfaces THIS message, not a generic wrap).
                    if (name and self._single_model_name
                            and _model_stem(name) == self._single_model_name):
                        continue
                    return (f"single-model launch loaded "
                            f"{self._single_model_name!r}; cannot switch to "
                            f"{name!r} live -- relaunch with model:={name} (or "
                            f"models:=... for hot switching)")
                name, _ = _split_active(name)
                if self._resolve_model_key(name) is None:
                    return (f"active_model={name!r} not found -- keys="
                            f"{sorted(self._registry)} stems="
                            f"{sorted(self._stem_to_key)}")
            elif p.name == 'model_conf':
                try:
                    _parse_model_conf(str(p.value))
                except ValueError as exc:
                    return str(exc)
            elif p.name == 'nms_iou' and float(p.value) <= 0.0:
                return ('nms_iou 0.0 means "as compiled" and is a launch '
                        'value; set a number in (0, 1] live')
        return ''

    def _on_parameter_change(self, params):
        from rcl_interfaces.msg import SetParametersResult
        params = changes(self, params)     # a declaration is not a change (B-145)
        if not params:
            return SetParametersResult(successful=True)
        fixed = [p.name for p in params if p.name not in LIVE_PARAMS]
        if fixed:
            if fixed == ['iou']:
                return SetParametersResult(
                    successful=False,
                    reason='iou is read once, when a .pt model is built. On '
                           'the vehicle set nms_iou, which changes the Hailo '
                           'NMS live.')
            return SetParametersResult(successful=False, reason=(
                f'{", ".join(fixed)}: read once at startup -- set it under '
                f'`nodes:` in bringup.yaml and restart. Live here: '
                f'{", ".join(LIVE_PARAMS)}'))
        # rclpy rejects the whole set when this says no, so the refusals are
        # decided first: the checks that need nothing applied, then the NMS
        # (the one change only a model can refuse; across models it is not all
        # or nothing, see _set_nms_live), and only then the changes that
        # cannot fail.
        why = self._live_refusal(params)
        if why:
            return SetParametersResult(successful=False, reason=why)
        nms = {('floor' if p.name == 'nms_floor' else 'iou'): float(p.value)
               for p in params if p.name in ('nms_floor', 'nms_iou')}
        if nms:
            why = self._set_nms_live(**nms)
            if why:
                return SetParametersResult(successful=False, reason=why)
            self.get_logger().info(
                '[DET  ] ' + ', '.join(f'nms_{k} → {v:.3f}' for k, v in nms.items())
                + ' (models configured again)')
        for p in params:
            if p.name == 'classes':
                classes_str = str(p.value).strip()
                new_allow   = (
                    None if not classes_str
                    else [c.strip() for c in classes_str.split(',') if c.strip()]
                )
                with self._swap_lock:
                    self._pending_allowlist = new_allow  # persists for async load
                    if self._det is not None:
                        self._det.update_allowlist(new_allow)
                    self._model_epoch += 1
                    self._publish_classes(classes_str)
                    self._publish_vision_info()
                    self._publish_generation_reset()
                self.get_logger().info(
                    f"[DET  ] classes → {new_allow or '*all*'}")

            elif p.name == 'active_model':
                name = str(p.value).strip()
                if not self._registry:
                    # `_live_refusal` let it through, so it names the loaded model.
                    self.get_logger().info(
                        f"[DET  ] active_model {name!r} already loaded "
                        f"(single-model launch) — no-op")
                    continue
                name, extra_names = _split_active(name)
                key = self._resolve_model_key(name)
                with self._swap_lock:      # a frame sees one pair (vl_9 M4)
                    self._det = self._registry[key]
                    self._active_name = key
                    self._set_extra(extra_names)
                    self._model_epoch += 1
                # The class filter belongs to "the" model: a live `classes`
                # set must survive the switch, as conf and max_det do, or
                # the classes the operator excluded come back (vl_10 F12).
                    if self._det is not None:
                        self._det.update_allowlist(self._pending_allowlist)
                    # A crop learned on the old target must not narrow the
                    # first look for the replacement.
                    if getattr(self, '_crop', None) is not None:
                        from .detection.rangecrop import RangeCrop
                        self._crop = RangeCrop()
                    self._publish_vision_info()
                    self._publish_model_classes()
                    self._publish_generation_reset()
                self.get_logger().info(
                    f"[DET  ] active_model → {key!r}"
                    + (f" (via stem {name!r})" if key != name else "")
                    + (f" + {self._extra_names}" if self._extra_names else ""))

            elif p.name == 'paused':
                state = 'paused' if p.value else 'resumed'
                self.get_logger().info(f"[DET  ] {state}")

            elif p.name == 'conf':
                new_conf = float(p.value)
                # Apply across the whole registry (mirror max_det) so a live
                # set_conf survives a later set_model switch -- otherwise it only
                # touched the active model and reverted to the launch conf on the
                # next switch. Single-model mode just updates self._det. Kept
                # under the install lock so a model still loading takes it too.
                with self._swap_lock:
                    self._pending_conf = new_conf
                    for det in (self._registry.values() if self._registry
                                else ([self._det] if self._det is not None else [])):
                        det.update_conf(new_conf)
                self.get_logger().info(f"[DET  ] conf → {new_conf:.3f}")

            elif p.name == 'assoc_conf':
                a = float(p.value)
                for det in (self._registry.values() if self._registry
                            else ([self._det] if self._det is not None else [])):
                    if hasattr(det, 'update_assoc_conf'):
                        det.update_assoc_conf(a if a > 0.0 else 1.0)
                self.get_logger().info(
                    f"[DET  ] assoc_conf → {a:.3f}"
                    + ("  (OFF)" if a <= 0.0 else
                       "  -- boxes below the control floor reach the tracker "
                       "for ASSOCIATION only, on detectors that support it"))

            elif p.name == 'model_conf':
                # Per-model override (CSV 'name=conf'); targets individual
                # registry entries and persists across active_model switches.
                self._pending_model_conf = str(p.value)
                self._apply_model_conf(self._pending_model_conf)

            elif p.name == 'masks':
                want = bool(p.value)
                takers = [d for d in (self._registry.values() if self._registry
                                      else ([self._det] if self._det is not None else []))
                          if hasattr(d, 'set_masks')]
                for det in takers:
                    det.set_masks(want)
                if takers:
                    self.get_logger().info(
                        f"[DET  ] masks → {want} ({len(takers)} segmentation "
                        f"model(s))")
                else:
                    # Not an error: a box-only launch is a valid configuration.
                    # But saying nothing would let a mission believe it had
                    # turned outlines on when no loaded model can produce one.
                    self.get_logger().warning(
                        f"[DET  ] masks → {want} IGNORED: no loaded model is a "
                        f"segmentation model. Contours will stay box corners.")

            elif p.name == 'max_det':
                new_max = int(p.value)
                # Apply across the whole registry so a model switch keeps the cap,
                # and under the install lock so a model still loading keeps it.
                with self._swap_lock:
                    self._pending_max_det = new_max
                    for det in (self._registry.values() if self._registry
                                else ([self._det] if self._det is not None else [])):
                        det.update_max_det(new_max)
                self.get_logger().info(f"[DET  ] max_det → {new_max}")

        return SetParametersResult(successful=True)
