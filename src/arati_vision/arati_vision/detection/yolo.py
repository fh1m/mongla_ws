"""YoloDetector — Ultralytics YOLO11 (or any compatible model file).

Robust to:
  * missing CUDA   -> select_device fails loudly with a friendly message
  * missing weights -> ultralytics auto-downloads on first call
  * empty results  -> infer() returns [] (never raises on a black frame)
  * cold start     -> one warmup forward pass on init so the first real
                      frame isn't 1-2 s of kernel compilation
  * class allowlist -> filtered AFTER inference so the model still uses its
                       full COCO context (better than retraining for two
                       classes); allowlist=None means "keep everything"
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Iterable, List, Optional

import numpy as np

from .detector import Detector, Detection, allow_ids_for
from .factory  import KNOWN_EXTENSIONS
from .gpu      import select_device
from .hef_file import load_class_index


# Maps our descriptive model names to Ultralytics' official short stems.
# Used only when no custom .pt exists in models/ — lets Ultralytics auto-download
# the right pretrained weights without the caller knowing the short stem.
#
# ROBOSUB-TESTED pretrained for sim/bench/webcam testing (COCO 80-class, person class):
#   yolov11n  — fastest; works on CPU  ← recommended default
#   yolov11s  — a notch more accurate
#
# Pool / competition custom models go in src/arati_vision/models/ as .pt files
# and do NOT need an alias entry.
_PRETRAINED_ALIASES: dict[str, str] = {
    # YOLO11 (recommended pretrained family — ROBOSUB tested)
    'yolov11n': 'yolo11n',
    'yolov11s': 'yolo11s',
    'yolov11m': 'yolo11m',
    'yolov11l': 'yolo11l',
    'yolov11x': 'yolo11x',
    # YOLO26 (previous pretrained family — kept for backwards compat)
    'yolo26_nano_pretrained':   'yolo26n',
    'yolo26_small_pretrained':  'yolo26s',
    'yolo26_medium_pretrained': 'yolo26m',
    'yolo26_large_pretrained':  'yolo26l',
    'yolo26_xlarge_pretrained': 'yolo26x',
}


def _find_src_models_dir() -> Optional[Path]:
    """Locate src/arati_vision/models/ from the installed or source path.

    Uses the same /install/ split trick as missions/__init__.py so this
    works correctly from both the installed package and a pre-build source tree.
    """
    this = Path(__file__).resolve()
    path_str = str(this)
    if '/install/' in path_str:
        ws_root = Path(path_str.split('/install/')[0])
        src_dir = ws_root / 'src' / 'arati_vision' / 'models'
        if src_dir.is_dir():
            return src_dir
    # Pre-build source tree: __file__ is src/arati_vision/arati_vision/detection/yolo.py
    candidate = Path(__file__).parent.parent.parent / 'models'
    if candidate.is_dir():
        return candidate
    return None


LFS_SIGNATURE = b'version https://git-lfs'


def _real(cand: Path) -> bool:
    """True for a model file; raises for a Git LFS pointer standing in for one.

    The weights are tracked in Git LFS. A clone that never ran `git lfs pull`
    (CI checks out with lfs: false) holds a ~130-byte text pointer under the
    model's name, which HailoRT or torch would reject as corrupt, far from the
    cause. A pointer is refused here, by name, with the fix."""
    if not cand.exists():
        return False
    with open(cand, 'rb') as f:
        if f.read(len(LFS_SIGNATURE)) == LFS_SIGNATURE:
            raise FileNotFoundError(
                f'{cand} is a Git LFS pointer, not the model: run `git lfs pull` '
                f'in the workspace (or copy the real file in) and rebuild')
    return True


def _has(module: str) -> bool:
    import importlib.util
    return importlib.util.find_spec(module) is not None


def _resolve_model_path(name: str) -> str:
    """The file a bare model name means on THIS computer (`_find_model_path`): of a .hef and the .pt beside it, the .pt where nothing
    can run a .hef and PyTorch is there. A model that got its .hef lost its detector on the simulator and every dev box: "No module
    named 'hailo_platform'", and the mission had no eyes (2026-12-26). A path that was spelled out is taken as it is, and on the vehicle,
    which has no PyTorch, a missing Hailo runtime still says so."""
    path = _find_model_path(name)
    if path != name and path.endswith('.hef') and not _has('hailo_platform') and _has('torch'):
        weights = Path(path).with_suffix('.pt')
        if _real(weights):
            return str(weights)
    return path


def _find_model_path(name: str) -> str:
    """Resolve a bare model name to a full path.

    ``$ARATI_HEF_DIR/<name>.hef`` is tried before the list below, when set.

    Priority order:
      1. Path as-is     — if *name* has a separator or a .pt or .hef extension.
      2. ARATI_HEF_DIR — ``$ARATI_HEF_DIR/<name>.hef`` when that variable is
                          set; checked before the source tree.
      3. Source tree    — workspace ``src/arati_vision/models/`` with ``<name>.hef``
                          first, then ``<name>.pt`` (checked before the share dir so
                          models work on any cloned device without a colcon build).
      4. Share dir      — ``<package_share>/models/`` in the same .hef then .pt
                          order, via ament_index (fallback for installed or
                          container deployments).
      5. Alias table    — maps descriptive names like ``yolo26_nano_pretrained``
                          to Ultralytics short stems like ``yolo26n`` so auto-
                          download works correctly (pretrained only).
      6. Fail loudly    — raise FileNotFoundError with helpful message.
                          Custom model names are NOT auto-downloaded; the pool
                          has no internet and a silent download attempt would
                          hang indefinitely.

    To use an absolute path: pass ``/path/to/model.pt`` or set
    ``model:=/abs/path.pt`` in the launch arg / models registry.
    """
    if os.sep in name or name.endswith('.pt') or name.endswith('.hef'):
        return name

    # ARATI_HEF_DIR FIRST, when it is set. `kutum/env.sh` exports it
    # since the Pi was set up and NOTHING read it, so the export was a lie: a
    # HEF that lived only there resolved to nothing, or worse to a stale .pt of
    # the same stem sitting in the source tree. Env beats tree because a
    # compiled artifact is a property of THIS machine, and a machine that has
    # one has been told where.
    hef_dir = os.environ.get('ARATI_HEF_DIR', '').strip()
    if hef_dir:
        cand = Path(os.path.expanduser(hef_dir)) / f'{name}.hef'
        if _real(cand):
            return str(cand)

    src_models = _find_src_models_dir()
    if src_models is not None:
        # .hef first: on the Pi + AI HAT+ it is the compiled artifact for THIS
        # machine; the .pt is the dev-box fallback (footage replay, training).
        for ext in KNOWN_EXTENSIONS:
            cand = src_models / f'{name}{ext}'
            if _real(cand):
                return str(cand)

    share_models_dir: Optional[str] = None
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('arati_vision')
        share_models_dir = str(Path(share) / 'models')
        for ext in KNOWN_EXTENSIONS:
            cand = Path(share) / 'models' / f'{name}{ext}'
            if _real(cand):
                return str(cand)
    except (ImportError, LookupError):
        # No ament (a bare checkout) or no installed package: no share dir.
        # Narrow on purpose: a broad except here swallowed the LFS refusal.
        pass

    # Map descriptive name → Ultralytics short stem for pretrained auto-download.
    if name in _PRETRAINED_ALIASES:
        return f'{_PRETRAINED_ALIASES[name]}.pt'

    # Not found locally and not a known pretrained alias.
    # Fail loudly: never trigger a network download for custom model names.
    searched = []
    if hef_dir:
        searched.append(f'  ARATI_HEF_DIR: {hef_dir}/{name}.hef')
    if share_models_dir:
        searched.append(f'  ament share:  {share_models_dir}/{name}{{.hef,.pt}}')
    if src_models:
        searched.append(f'  source tree:  {src_models}/{name}{{.hef,.pt}}')
    raise FileNotFoundError(
        f"Model {name!r} not found locally.\n"
        + ('\n'.join(searched) + '\n' if searched else '')
        + f"To fix:\n"
          f"  1. Place {name}.pt in src/arati_vision/models/ and rebuild:\n"
          f"       colcon build --packages-select arati_vision\n"
          f"  2. Use an absolute path in the launch arg:\n"
          f"       model:=/abs/path/to/{name}.pt\n"
          f"       models:=\"{name}=/abs/path/to/{name}.pt\"\n"
          f"  3. For Ultralytics pretrained weights (auto-download OK):\n"
          f"       {sorted(_PRETRAINED_ALIASES)}"
    )


class YoloDetector(Detector):
    name = 'yolo'

    def __init__(self, *, model_path='yolov11n', device='cuda:0',
                 conf=0.35, iou=0.5, imgsz=640, half=True, max_det=100,
                 class_allowlist: Optional[Iterable[str]] = None,
                 warmup=True, logger=None):
        import torch
        from ultralytics import YOLO

        self._log     = logger
        self._device  = select_device(device, logger=logger)
        # Let cuDNN benchmark fastest convolution algorithm on first few forward passes.
        # Must be set before model construction so cuDNN sees it during layer setup.
        if self._device.startswith('cuda'):
            torch.backends.cudnn.benchmark = True
        self._conf    = float(conf)
        self._iou     = float(iou)
        self._imgsz   = int(imgsz)
        self._half    = bool(half) and self._device.startswith('cuda')
        # Said only when it is on: naming it at all prints a deprecation warning a picture.
        self._fp16    = {'half': True} if self._half else {}
        # Cap on post-NMS detections per frame. Bounds the NMS topk + the Python
        # per-box loop so a textured target spraying many candidates can't tank a
        # frame. ponytail: 100 is generous headroom over any real RoboSub frame;
        # drop it (live param) toward ~10 if bench shows NMS is the FPS culprit.
        self._max_det = int(max_det)

        resolved_path = _resolve_model_path(model_path)
        # All Arati models are detectors; say so rather than let ultralytics guess.
        self._model = YOLO(resolved_path, task='detect')
        try:
            self._model.to(self._device)
        except Exception as exc:
            raise RuntimeError(
                f"failed to move {resolved_path!r} to {self._device}: {exc!r}") from exc
        if self._log:
            self._log.info(f"[YOLO ] backend=PyTorch .pt  ({Path(resolved_path).name})")

        # Prefer class names from a sidecar YAML (e.g. yolo26_nano_pretrained.yaml)
        # so custom models can override the embedded names table.
        yaml_names = load_class_index(resolved_path)
        self._names = yaml_names if yaml_names else dict(getattr(self._model, 'names', {}) or {})

        if self._log and self._names:
            cols = 5
            rows = [list(self._names.items())[i:i+cols]
                    for i in range(0, len(self._names), cols)]
            table = '\n    '.join(
                '  '.join(f'{cid:3d}: {cname:<15s}' for cid, cname in row)
                for row in rows)
            self._log.info(
                f"[YOLO ] model: {Path(resolved_path).name} ({imgsz}×{imgsz})\n"
                f"[YOLO ] available classes ({len(self._names)}):\n    {table}")

        self._allow_ids = None
        self.update_allowlist(class_allowlist)

        self._ready = False
        self.warmup_ms = None
        if warmup:
            self._do_warmup()
        self._ready = True

        if self._log:
            active = self._allowlist_repr()
            self._log.info(
                f"[YOLO ] {Path(resolved_path).name} ready on {self._device}  "
                f"conf={self._conf}  iou={self._iou}  imgsz={self._imgsz}  "
                f"half={self._half}  active_filter={active}")

    def _allowlist_repr(self):
        if self._allow_ids is None:
            return '*'
        return sorted(self._names[i] for i in self._allow_ids)

    def _do_warmup(self, warmup_passes: int = 3):
        # Run multiple passes at full imgsz so cuDNN benchmarks and caches the
        # optimal convolution algorithm before real inference begins.
        import time as _t
        dummy = np.zeros((self._imgsz, self._imgsz, 3), dtype=np.uint8)
        times = []
        for i in range(warmup_passes):
            t0 = _t.perf_counter()
            try:
                self._model.predict(
                    dummy, conf=self._conf, iou=self._iou, imgsz=self._imgsz,
                    device=self._device, max_det=self._max_det, **self._fp16,
                    verbose=False)
            except Exception as exc:
                if self._log:
                    self._log.warning(
                        f"[YOLO ] warmup pass {i+1}/{warmup_passes} failed (non-fatal): {exc!r}")
                break
            times.append((_t.perf_counter() - t0) * 1e3)
        # First pass = one-time kernel setup; last = steady. MEASURED, logged.
        self.warmup_ms = (times[0], times[-1]) if times else None
        if self._log and times:
            self._log.info(f"[YOLO ] warmup: first pass {times[0]:.0f} ms, "
                           f"last {times[-1]:.0f} ms over {len(times)} passes")

    def infer(self, frame_bgr: np.ndarray) -> List[Detection]:
        if frame_bgr is None or frame_bgr.size == 0:
            return []
        results = self._model.predict(
            frame_bgr,
            conf=self._conf, iou=self._iou, imgsz=self._imgsz,
            device=self._device, max_det=self._max_det, **self._fp16,
            verbose=False)
        if not results:
            return []
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return []

        xyxy   = boxes.xyxy.detach().cpu().numpy()
        conf   = boxes.conf.detach().cpu().numpy()
        cls_id = boxes.cls.detach().cpu().numpy().astype(int)

        out: List[Detection] = []
        for (x1, y1, x2, y2), score, cid in zip(xyxy, conf, cls_id):
            if self._allow_ids is not None and cid not in self._allow_ids:
                continue
            out.append(Detection(
                class_id=int(cid),
                class_name=str(self._names.get(int(cid), str(int(cid)))),
                score=float(score),
                xyxy=(float(x1), float(y1), float(x2), float(y2)),
            ))
        return out

    def update_allowlist(self, class_allowlist):
        """Hot-swap the class filter without reloading the model.

        class_allowlist -- list of class name strings, or None to keep all.
        Called by detector_node when the 'classes' ROS param changes live.
        """
        self._allow_ids = allow_ids_for(self._names, class_allowlist,
                                        log=self._log, tag='[YOLO ]')

    def update_conf(self, conf: float) -> None:
        self._conf = float(conf)

    def update_max_det(self, max_det: int) -> None:
        self._max_det = max(int(max_det), 1)

    def is_ready(self) -> bool:
        return self._ready

    def close(self) -> None:
        self._model = None
