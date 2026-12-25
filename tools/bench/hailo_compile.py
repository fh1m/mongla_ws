#!/usr/bin/env python3
"""Compile an ultralytics checkpoint to a HEF, reproducibly.

Run it through `tools/bench/hailo_compile.sh`, never directly. That wrapper owns
the venv and clears `PYTHONPATH`, and without it the DFC silently imports the
ROS overlay's onnx and dies claiming `onnx.mapping` is missing.

    ./tools/bench/hailo_compile.sh gate_sharks --nms-score-th 0.05

Why this tool exists. A HEF carries the NMS score threshold it was compiled
with. The detector now configures every graph at 0.05 (measured-bars 79), but
for months nothing did, and the compiled value was the floor. Parsing all
four deployed HEFs on 2026-09-24 found `sauvc_sim` and `bin_fire_blood` at 0.050, stock `yolov11n` at 0.200 -- and
`gate_sharks`, the COMPETITION model, at 0.200. Every host-side bar
below 0.20 was decoration on that model, including the murky profile's 0.10
and a measured underwater score p10 of 0.167 the chip could not emit (B-58).

Nothing caught it because a threshold set too low never errors. It simply
stops changing anything, which is indistinguishable from a bar that was
already permissive enough. So this tool PRINTS the baked threshold it compiled
and tells you to parse the result -- a compile that succeeds is not a result.

THE STEPS, and why each is where it is:

  1. export   .pt -> .onnx    ultralytics, opset 11, nms=False
  2. discover end nodes       the six detect-head convolutions, READ from the
                              graph rather than hardcoded -- they are at
                              `model.22` for YOLOv8 and `model.23` for YOLO11,
                              and a wrong guess yields a HEF that compiles and
                              detects nothing
  3. parse    .onnx -> .har   cut at those nodes; the decode belongs to Hailo
  4. optimise                 INT8, calibrated on REAL frames
  5. compile  .har -> .hef

The calibration set is not a formality. INT8 quantisation picks its scales
from whatever it is shown. Calibrating on clean or synthetic imagery and then
flying in murky water is how a model loses its faintest detections -- exactly
the ones the low score threshold exists to keep. Frames come from the real
archive via `archive_root.py`, and this refuses to run without them rather
than quietly substituting random noise.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import pathlib
import random
import re
import subprocess
import sys
import time

_HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE))
sys.path.insert(1, str(_HERE.parent))  # tools/: shared libraries

# The six detect-head convolutions, in the order Hailo expects: the bbox
# regression and class branch of each scale, interleaved.
_HEAD = re.compile(r'/cv[23]\.(\d+)/cv[23]\.\d+\.2/Conv$')
# Calibration frames, cached across builds (calib_frames).
_CALIB_CACHE = pathlib.Path.home() / 'hailo_work' / 'calib'
_VIDEO = ('.mp4', '.mkv', '.mov', '.avi', '.MP4', '.MKV')


def export_onnx(pt: pathlib.Path, imgsz: int) -> pathlib.Path:
    """ultralytics lives in the SYSTEM env, not the DFC venv -- the two have
    incompatible numpy pins -- so the export runs out of process."""
    out = pt.with_suffix('.onnx')
    # A path is not model identity: training can replace best.pt in place,
    # and this invocation may request another image size. Always export the
    # requested checkpoint/settings before the much longer Hailo compilation.
    print(f'[hailo] exporting {pt.name} -> onnx')
    subprocess.run(
        ['python3', '-c',
         'import sys;from ultralytics import YOLO;'
         'YOLO(sys.argv[1]).export(format="onnx", imgsz=int(sys.argv[2]),'
         ' opset=11, simplify=True, nms=False, dynamic=False)',
         str(pt), str(imgsz)],
        check=True, env={k: v for k, v in os.environ.items()
                         if k != 'PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION'})
    return out


def end_nodes(onnx_path: pathlib.Path) -> list:
    """Read the cut points out of the graph.

    Hardcoding these is how you get a HEF that compiles cleanly and detects
    nothing: the head sits at `model.22` on YOLOv8 and `model.23` on YOLO11,
    and nothing downstream complains about cutting in the wrong place.
    """
    import onnx
    g = onnx.load(str(onnx_path)).graph
    found = [n.name for n in g.node
             if n.op_type == 'Conv' and _HEAD.search(n.name)]
    if len(found) != 6:
        raise SystemExit(
            f'[hailo] REFUSING: found {len(found)} detect-head convolutions, '
            f'expected 6. This export does not have the shape this tool knows '
            f'how to cut. Inspect it before compiling:\n  '
            + '\n  '.join(found))
    # Sort by scale, then bbox branch (cv2) before class branch (cv3).
    return sorted(found, key=lambda n: (int(_HEAD.search(n).group(1)),
                                        '/cv3.' in n))


def _keyframes(clip, imgsz: int, pick=None) -> list:
    """The keyframes of a clip (those indexed in `pick`, or all), RGB,
    resized to imgsz x imgsz.

    Keyframes only (`-skip_frame nokey`): they decode without the frames
    between them, so a clip costs one pass with no seeking. The exact seeks
    this replaced decoded forward from the previous keyframe each time, and
    1024 of them across long 1080p clips were most of a 30-minute build.
    Still real frames from the whole clip, which is what calibration needs.
    """
    import numpy as np
    # Only the picked keyframes are scaled and copied out: scaling every 1080p
    # keyframe to keep a few was most of what was left of the cost.
    sel = ('select=' + '+'.join(f'eq(n\\,{i})' for i in pick) + ',') if pick else ''
    cmd = ['ffmpeg', '-v', 'error', '-skip_frame', 'nokey', '-i', str(clip),
           '-vsync', 'vfr', '-vf', f'{sel}scale={imgsz}:{imgsz}',
           '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-']
    try:
        r = subprocess.run(cmd, capture_output=True, check=False, timeout=600)
    except (OSError, subprocess.TimeoutExpired) as e:
        print(f'[hailo] WARNING: {pathlib.Path(clip).name}: {type(e).__name__}')
        return []
    raw = r.stdout
    if r.returncode != 0:
        # A clip that failed part way is said, never quietly short.
        print(f'[hailo] WARNING: {pathlib.Path(clip).name}: ffmpeg exit {r.returncode}: '
              f'{r.stderr.decode(errors="replace").strip()[-200:]}')
    size = imgsz * imgsz * 3
    return [np.frombuffer(raw[i:i + size], np.uint8).reshape(imgsz, imgsz, 3)
            for i in range(0, len(raw) - size + 1, size)]


def _keyframe_count(clip) -> int:
    """Keyframes in a clip, from the packet flags: read, never decoded."""
    cmd = ['ffprobe', '-v', 'error', '-select_streams', 'v:0',
           '-show_entries', 'packet=flags', '-of', 'csv=p=0', str(clip)]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, check=False,
                             timeout=300).stdout
    except (OSError, subprocess.TimeoutExpired):
        return 0
    return sum(1 for line in out.splitlines() if line.startswith('K'))


def allocate(counts: list, n: int) -> list:
    """How many frames to take from each clip: as even as the clips allow,
    never more than a clip's own keyframes, so no frame is counted twice.
    A clip with fewer keyframes than its share gives them all and the rest
    is spread over the clips that have more (water-filling)."""
    take = [0] * len(counts)
    left, open_ = n, [i for i, c in enumerate(counts) if c > 0]
    while left > 0 and open_:
        share = max(1, left // len(open_))
        for i in list(open_):
            if left == 0:
                break
            k = min(share, counts[i] - take[i], left)
            take[i] += k
            left -= k
            if take[i] >= counts[i]:
                open_.remove(i)
    return take


def unique_clips(clips) -> list:
    """One clip per content. The same footage filed twice (the archive holds
    two such pairs) would take two shares of the calibration and give one set
    of frames. Keyed by size and the first MiB, which tells clips apart."""
    unique = {}
    for c in clips:
        with open(c, 'rb') as fh:
            unique.setdefault((pathlib.Path(c).stat().st_size,
                               hashlib.sha1(fh.read(1 << 20)).digest()), c)
    copies = [pathlib.Path(c).name for c in clips if c not in unique.values()]
    if copies:
        print(f'[hailo] calibration: {len(copies)} clip(s) copy another and are '
              f'read once: {", ".join(copies)}')
    return sorted(unique.values())


def held_out_frames(imgsz: int, roots=(), clips_n: int = 4, per: int = 64):
    """Frames for the INT8 check that the calibration did not take.

    Calibration takes keyframes only, so a second calibration draw would hand
    back the same frames and the check would score the model on its own
    calibration. These are evenly spaced frames of a few archive clips, which
    land on a keyframe only as often as keyframes occur; that share is printed
    as the bound on the overlap. (Matching by hash cannot work: these are
    scaled by cv2 and the calibration by ffmpeg, so equal pictures differ.)
    """
    import numpy as np
    import cv2
    from archive_root import archive_root
    from hailo_int8_shift import frames as clip_frames
    roots = [pathlib.Path(r) for r in roots] or [pathlib.Path(archive_root())]
    clips = sorted(p for r in roots for p in r.rglob('*') if p.suffix.lower() in _VIDEO)
    random.Random(1).shuffle(clips)
    out = []
    for c in clips[:clips_n]:
        cap = cv2.VideoCapture(str(c))
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        cap.release()
        share = _keyframe_count(c) / total if total else float('nan')
        print(f'[hailo] held out: {per} frames of {c.name}, keyframes {share:.1%} '
              f'of its frames (the most of these calibration can have seen)')
        out.append(clip_frames(str(c), per, imgsz))
    return np.concatenate(out).astype('float32')


def calib_frames(n: int, imgsz: int, seed: int = 0, roots=(), exclude=()):
    """Real frames, sampled across the whole archive rather than one clip.

    Drawing them from one video would calibrate on one venue's water, which is
    the same mistake as calibrating on synthetic imagery wearing a disguise.
    """
    import numpy as np
    from archive_root import archive_root

    # Every footage root named, the archive's by default. The verify clips are
    # left out: a frame the model was calibrated on cannot also be the check.
    roots = [pathlib.Path(r) for r in roots] or [pathlib.Path(archive_root())]
    root = ', '.join(str(r) for r in roots)
    skip = {pathlib.Path(c).resolve() for c in exclude}
    t0 = time.monotonic()
    clips = sorted({p.resolve() for r in roots for p in r.rglob('*')
                    if p.suffix.lower() in _VIDEO} - skip)
    # The frames depend only on the archive, n, imgsz and seed, and sampling
    # them (a walk of the archive, then seeks into long 1080p clips that each
    # decode from a keyframe) cost minutes on every build. Cached beside the
    # build products, keyed by all four, so only a changed archive pays again.
    key = hashlib.sha1('\n'.join(f'{c}:{c.stat().st_size}' for c in clips).encode()
                       + f'|{n}|{imgsz}|{seed}'.encode()).hexdigest()[:12]
    cache = _CALIB_CACHE / f'calib_{n}_{imgsz}_{seed}_{key}.npy'
    if cache.exists():
        arr = np.load(cache)
        print(f'[hailo] calibration: {len(arr)} cached frames ({cache.name}), '
              f'{time.monotonic() - t0:.1f} s')
        return arr
    clips = unique_clips(clips)
    if not clips:
        raise SystemExit(
            f'[hailo] REFUSING: no video under {root}. INT8 scales taken from '
            f'synthetic data lose the faintest detections in real water, so '
            f'this will not substitute noise. Set ARATI_ARCHIVE.')
    random.Random(seed).shuffle(clips)
    # Each clip gives at most its own keyframes: a short clip asked for more
    # than it holds would repeat frames while the count still read n, the
    # quiet loss of variety that a calibration set must not have (B-61).
    # Clips are read side by side: each is an ffprobe or ffmpeg process, so
    # threads are enough, and six keep RAM bounded to six clips' picks.
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=6) as pool:
        counts = list(pool.map(_keyframe_count, clips))
        # 15 % spare: a clip cut from another with `-c copy` shares its
        # keyframes without sharing its bytes, and the repeats are dropped below.
        take = allocate(counts, int(n * 1.15))
        jobs = [(c, [int(cnt * (j + 0.5) / k) for j in range(k)])
                for c, cnt, k in zip(clips, counts, take) if k]
        picked = list(pool.map(lambda job: _keyframes(job[0], imgsz, job[1]), jobs))
    print(f'[hailo] calibration: {sum(counts)} keyframes in {len(clips)} clips, '
          f'counted and picked in {time.monotonic() - t0:.0f} s')
    out, digests = [], set()
    for keys in picked:
        for img in keys:
            d = hashlib.sha1(img.tobytes()).digest()
            if d not in digests:            # a still scene repeats a keyframe
                digests.add(d)
                out.append(img)
    used = sum(1 for k in take if k)
    if len(out) > n:                   # thin the spare evenly, every clip keeps its share
        out = [out[int(i * len(out) / n)] for i in range(n)]
    if len(out) < n:
        raise SystemExit(f'[hailo] REFUSING: only {len(out)} distinct frames of '
                         f'{n} across {len(clips)} clips. Add footage; repeating '
                         f'frames would read as {n} and calibrate on less.')
    print(f'[hailo] calibration: {len(out)} distinct frames from {used} of '
          f'{len(clips)} clips under {root}, sampled in {time.monotonic() - t0:.0f} s')
    # uint8, NOT float32. 1024 x 640 x 640 x 3 is 1.26 GB as uint8 and
    # 5.0 GB as float32 -- and it was that 5 GB which pushed me to cut the set
    # to 256 frames, crossing the DFC's 1024 optimisation cliff and producing
    # the corrupted HEF in B-61. The DFC casts internally, so staging narrow
    # costs nothing and removes the reason to shrink the set.
    arr = np.stack(out[:n]).astype('uint8')
    _CALIB_CACHE.mkdir(parents=True, exist_ok=True)
    np.save(cache, arr)
    return arr


def calib_pictures(folder, n: int, imgsz: int, seed: int = 0):
    """n pictures of a training set (training/pack.py), set as the vehicle sets a frame: whole, in a grey square.

    What the chip's scales should be taken from is what the model was taught on, props and all. Films of
    another season show it water and few of its props.
    """
    import cv2
    import numpy as np
    found = sorted(p for p in pathlib.Path(folder).rglob('*') if p.suffix.lower() in ('.jpg', '.png'))
    if len(found) < n:
        raise SystemExit(f'[hailo] REFUSING: {len(found)} pictures under {folder}, {n} wanted')
    out = np.full((n, imgsz, imgsz, 3), 114, np.uint8)
    for k, p in enumerate(random.Random(seed).sample(found, n)):
        im = cv2.imread(str(p))[..., ::-1]
        s = imgsz / max(im.shape[:2])
        im = cv2.resize(im, (round(im.shape[1] * s), round(im.shape[0] * s)))
        y, x = (imgsz - im.shape[0]) // 2, (imgsz - im.shape[1]) // 2
        out[k, y:y + im.shape[0], x:x + im.shape[1]] = im
    print(f'[hailo] calibration: {n} pictures of {len(found)} under {folder}')
    return out


DFC_MIN_CALIB = 1024
_DOWNGRADE = re.compile(r'Reducing optimization level to (\d+)')


def downgrade_reasons(*, frames: int, gpu, log_lines=()) -> list:
    """Every reason this build would silently lose optimisation (issue #47).

    The DFC drops AdaRound and fine-tuning in TWO cases, warns, and carries on:
    fewer than 1024 calibration images, or no GPU. Either way the HEF compiles,
    loads, runs at full speed, and returns degraded scores. Checked three ways,
    because each alone has a hole:
      - the frames ACTUALLY DELIVERED, not requested (`calib_frames` accepts
        as few as half of what was asked);
      - the GPU, BEFORE the hour-long optimise (`gpu` None = could not tell);
      - the DFC's own warning, scraped from its log AFTER, which catches any
        reason this list does not know about.
    """
    why = []
    if frames < DFC_MIN_CALIB:
        why.append(f'{frames} calibration frames delivered, below the DFC\'s '
                   f'{DFC_MIN_CALIB}')
    if gpu is False:
        why.append('no GPU visible: the DFC drops to optimisation level 0')
    for line in log_lines:
        m = _DOWNGRADE.search(str(line))
        if m:
            why.append(f'the DFC reported: {m.group(0)}')
    return why


# The other way a full build goes wrong: The optimiser itself (2026-11-06).
# The shipped gate_sharks.hef passed every downgrade check -- 1038 frames, a
# GPU, level 2 -- and its Quantization-Aware Fine-Tuning DIVERGED: distill
# losses rose 0.13 -> 0.26 across epochs and conv54 sat at 1.000. On the DFC
# emulator that build loses a median 0.339 of confidence on gate footage
# where a level-0 build of the same model loses -0.010
# (tools/bench/hailo_int8_shift.py, measured-bars). Nothing warned. So the optimised
# model is checked against its own float self on frames it was NOT
# calibrated on, and a large shift refuses the compile.
#
# 0.10: the healthy builds measured so far sit at -0.01 (emulator, level 0)
# and 0.04-0.06 (chip vs .pt, gate_rescue_repair); the diverged one at 0.34.
MAX_INT8_SHIFT = 0.10
MIN_VERIFY_FRAMES = 16


def int8_shift_reasons(stats: dict, max_shift: float = MAX_INT8_SHIFT) -> list:
    """Why an optimised model's INT8 scores cannot be trusted, from the
    `hailo_int8_shift.shift_stats` of fp vs quantised on held-out frames."""
    if stats.get('n', 0) < MIN_VERIFY_FRAMES:
        return [f'only {stats.get("n", 0)} held-out frames scored >= 0.25 on '
                f'the float path (need {MIN_VERIFY_FRAMES}): INT8 accuracy is '
                f'UNVERIFIED -- pass --verify-clip footage containing a target']
    if stats['median'] > max_shift:
        return [f'INT8 loses a median {stats["median"]:.3f} of confidence '
                f'against the float model (bar {max_shift:.2f}, p90 '
                f'{stats["p90"]:.3f}): the optimiser degraded this build']
    return []


def _gpu_visible():
    """True / False if TensorFlow (which the DFC runs on) can say; else None."""
    try:
        import tensorflow as tf
        return bool(tf.config.list_physical_devices('GPU'))
    except Exception:                       # noqa: BLE001 -- unknown, not absent
        return None


def class_names(pt: pathlib.Path) -> list:
    import yaml
    side = pt.with_suffix('.yaml')
    if not side.exists():
        raise SystemExit(
            f'[hailo] REFUSING: no sidecar {side.name}. A .hef carries no '
            f'names table, so without it the detector allowlist is empty and '
            f'it returns [] every frame while looking healthy.')
    d = yaml.safe_load(side.read_text())
    names = d.get('names', d)
    if isinstance(names, dict):
        return [names[k] for k in sorted(names)]
    return list(names)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('model', help='name under --models, e.g. gate_sharks')
    ap.add_argument('--models', default=str(
        _HERE.parents[1] / 'src/arati_vision/models'))
    ap.add_argument('--out', default=str(pathlib.Path.home() / 'hailo_work'))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--nms-score-th', type=float, default=0.05)
    ap.add_argument('--nms-iou-th', type=float, default=0.70)
    # 1024 is a cliff, not a guideline. Below it the DFC prints
    #
    #   [warning] Reducing optimization level to 1 (the accuracy won't be
    #   optimized and compression won't be used) because there's less data
    #   than the recommended amount (1024)
    #
    # and silently drops AdaRound and Quantization-Aware Fine-Tuning. The HEF
    # still compiles, still loads, still runs at full speed -- and returns
    # corrupted scores. Measured: a 258-frame build scored `repair` 0.86 on
    # every frame of gate.mkv where the .pt scored `gate` 0.53-0.89 (B-61).
    #
    # I set this to 256 myself to avoid an OOM, which is how the cliff got
    # crossed. The memory problem is real -- 1024 x 640 x 640 x 3 float32 is
    # 5.0 GB resident -- and the fix is uint8 staging in `calib_frames`, not a
    # smaller set. `--allow-reduced-optimization` exists for a deliberate
    # throwaway build and says so in the log.
    ap.add_argument('--calib-frames', type=int, default=1024)
    ap.add_argument('--calib-root', action='append', default=[],
                    help='a footage folder to calibrate on, repeatable (default: '
                         'the archive). Name the current season\'s water: the '
                         'models compiled are that season\'s')
    ap.add_argument('--calib-pictures', type=pathlib.Path, metavar='PACK',
                    help='calibrate on the training pictures of a pack (training/pack.py) instead of films')
    ap.add_argument('--har-only', action='store_true',
                    help='stop after the optimise: enough for training/chip.py to score it')
    ap.add_argument('--allow-reduced-optimization', action='store_true',
                    help='proceed below 1024 frames; the HEF will have '
                         'corrupted scores and must not be deployed')
    # The escape hatch for a layer that will not quantise. Some models fail
    # with, for example:
    #
    #   NegativeSlopeExponentNonFixable: Quantization failed in layer
    #   <model>/conv54 due to unsupported required slope. Desired shift is
    #   8.0, but op has only 8 data bits.
    #
    # That means the layer's weight/activation range is too wide for INT8 --
    # a property of how the model was TRAINED (unfolded batch-norm, or an
    # unusually wide activation), not of the calibration set. It is NOT fixed
    # by more frames: `gate_candidate` failed on the SAME 1024-frame set that
    # compiled `gate_sharks` cleanly, which is what rules the
    # calibration set out as the cause.
    #
    # Raising just that layer to 16-bit costs a little throughput on one layer
    # and leaves the rest INT8. Name the layer the error names; blanket
    # 16-bit would quietly discard the accelerator's main advantage.
    ap.add_argument('--verify-clip', action='append', default=[],
                    help='footage containing a target, for the INT8 check '
                         'after the optimise (default: a fresh archive sample)')
    ap.add_argument('--allow-int8-shift', action='store_true',
                    help='compile even if INT8 loses more than '
                         f'{MAX_INT8_SHIFT} of confidence; must not be deployed')
    ap.add_argument('--finetune', choices=('on', 'off'), default='off',
                    help='off disables Quantization-Aware Fine-Tuning, for a '
                         'model whose fine-tune diverges (see MAX_INT8_SHIFT)')
    ap.add_argument('--a16-layers', default='',
                    help='comma-separated layers to keep at 16-bit, for ones '
                         'that fail INT8 quantisation (see the error text)')
    a = ap.parse_args()

    pt = (pathlib.Path(a.models) / f'{a.model}.pt').resolve()   # before the chdir below
    if not pt.exists():
        raise SystemExit(f'[hailo] no checkpoint {pt}')
    if a.calib_pictures:
        a.calib_pictures = a.calib_pictures.expanduser().resolve()
    out = pathlib.Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    # The DFC writes its logs (acceleras.log, allocator.log, hailo_sdk.*.log)
    # into the WORKING directory. Run from the output directory so they land
    # beside the artifact they describe -- they were committed to the repo by
    # accident once -- and so the downgrade scan below reads THIS run's log.
    os.chdir(out)

    names = class_names(pt)
    onnx_path = export_onnx(pt, a.imgsz)
    ends = end_nodes(onnx_path)
    print(f'[hailo] {a.model}: {len(names)} classes {names}')
    print('[hailo] cutting at:\n  ' + '\n  '.join(ends))

    from hailo_sdk_client import ClientRunner

    runner = ClientRunner(hw_arch='hailo8')
    runner.translate_onnx_model(
        str(onnx_path), a.model,
        start_node_names=['images'],
        end_node_names=ends,
        net_input_shapes={'images': [1, 3, a.imgsz, a.imgsz]})

    har = out / f'{a.model}_parsed.har'
    runner.save_har(str(har))
    print(f'[hailo] parsed -> {har.name}')

    # The threshold this whole tool is about. It is compiled in here and
    # cannot be changed afterwards by any runtime setting.
    script = (
        'normalization1 = normalization([0.0, 0.0, 0.0], '
        '[255.0, 255.0, 255.0])\n'
        f'nms_postprocess(meta_arch=yolov8, engine=cpu, '
        f'classes={len(names)}, '
        f'nms_scores_th={a.nms_score_th}, nms_iou_th={a.nms_iou_th})\n')
    for layer in [s.strip() for s in a.a16_layers.split(',') if s.strip()]:
        # The layer name the DFC reports is `<model>/<layer>`; the script
        # wants it bare, so accept either spelling rather than making the
        # caller reformat an error message.
        bare = layer.split('/')[-1]
        script += (f'quantization_param([{bare}], '
                   f'precision_mode=a16_w16)\n')
        print(f'[hailo] WARNING: {bare} kept at 16-bit: it would not quantise to '
              f'INT8. The rest of the network is unaffected.')
    if a.finetune == 'off':
        script += 'post_quantization_optimization(finetune, policy=disabled)\n'
    runner.load_model_script(script)
    print(f'[hailo] model script:\n{script}')

    # The cliff, refused before the hour is spent. Issue #47 asked for a
    # build guard on the DFC's "Reducing optimization level" warning; this is
    # it, checked on the input rather than scraped from the log, so it fires
    # before the 40-minute optimise rather than after.
    if a.calib_frames < 1024 and not a.allow_reduced_optimization:
        raise SystemExit(
            f'[hailo] REFUSING: {a.calib_frames} calibration frames is below '
            f'the DFC\'s 1024 threshold. Below it the compiler drops AdaRound '
            f'and Quantization-Aware Fine-Tuning, and the HEF compiles, loads '
            f'and runs at full speed while returning CORRUPTED SCORES -- a '
            f'258-frame build read `repair` 0.86 on every frame where the .pt '
            f'read `gate` 0.53-0.89 (B-61). Raise --calib-frames, or pass '
            f'--allow-reduced-optimization for a throwaway build that must '
            f'not be deployed.')
    if a.calib_frames < 1024:
        print('[hailo] WARNING: REDUCED OPTIMIZATION requested. This HEF will have '
              'corrupted scores. Do not deploy it.')

    frames = (calib_pictures(a.calib_pictures / 'images/train', a.calib_frames, a.imgsz) if a.calib_pictures
              else calib_frames(a.calib_frames, a.imgsz, roots=a.calib_root, exclude=a.verify_clip))
    gpu = _gpu_visible()
    before = downgrade_reasons(frames=len(frames), gpu=gpu)
    if before and not a.allow_reduced_optimization:
        raise SystemExit('[hailo] REFUSING before the optimise: '
                         + '; '.join(before) + '. --allow-reduced-optimization '
                         'for a throwaway build that must not be deployed.')

    import logging

    class _Keep(logging.Handler):
        lines: list = []

        def emit(self, record):
            _Keep.lines.append(record.getMessage())

    keep = _Keep(level=logging.WARNING)
    logging.getLogger().addHandler(keep)
    # The DFC also writes its own log file in the working directory, through
    # a logger that may not propagate; read what this optimise appended.
    dfc_log = pathlib.Path.cwd() / 'hailo_sdk.client.log'
    start = dfc_log.stat().st_size if dfc_log.exists() else 0
    t_opt = time.monotonic()
    try:
        runner.optimize(frames)
    finally:
        print(f'[hailo] optimise: {time.monotonic() - t_opt:.0f} s '
              f'({"GPU" if gpu else "CPU"})')
        logging.getLogger().removeHandler(keep)
    if dfc_log.exists():
        with dfc_log.open('r', errors='replace') as fh:
            fh.seek(start)
            _Keep.lines.extend(fh.read().splitlines())
    after = downgrade_reasons(frames=len(frames), gpu=gpu,
                              log_lines=_Keep.lines)
    if after and not a.allow_reduced_optimization:
        raise SystemExit('[hailo] REFUSING after the optimise -- nothing was '
                         'compiled: ' + '; '.join(after))
    opt = out / f'{a.model}_optimized.har'
    runner.save_har(str(opt))
    (out / f'{a.model}.yaml').write_text(pt.with_suffix('.yaml').read_text())       # chip.py needs the names
    print(f'[hailo] optimised -> {opt.name}')
    if a.har_only:
        return 0

    # The optimised model against its own float self, on frames it was not
    # calibrated on -- the second, independent observation.
    import numpy as np
    from hailo_int8_shift import frames as clip_frames, int8_vs_fp
    held = (np.concatenate([clip_frames(c, 100, a.imgsz) for c in a.verify_clip])
            if a.verify_clip else
            calib_pictures(a.calib_pictures / 'images/val', 256, a.imgsz).astype('float32') if a.calib_pictures
            else held_out_frames(a.imgsz, a.calib_root))
    shift = int8_vs_fp(runner, held)
    print(f'[hailo] INT8 vs float on {len(held)} held-out frames: n={shift["n"]} '
          f'median {shift["median"]:+.3f} p90 {shift["p90"]:+.3f}')
    bad = int8_shift_reasons(shift)
    if bad and not a.allow_int8_shift:
        raise SystemExit('[hailo] REFUSING after the optimise -- nothing was '
                         'compiled: ' + '; '.join(bad) + '. Try --finetune off, '
                         'or --allow-int8-shift for a build that must not be '
                         'deployed.')
    # Provenance beside the artifact, so a runtime or a reviewer can see what
    # this HEF was built with rather than infer it.
    (out / f'{a.model}.hef.provenance.txt').write_text(
        f'checkpoint_sha256: {hashlib.sha256(pt.read_bytes()).hexdigest()}\n'
        f'onnx_sha256: {hashlib.sha256(onnx_path.read_bytes()).hexdigest()}\n'
        f'imgsz: {a.imgsz}\n'
        'export: opset=11 simplify=True nms=False dynamic=False\n'
        f'calibration_frames: {len(frames)}\n'
        f'gpu_visible: {gpu}\n'
        f'reduced_optimization: {bool(after)}\n'
        f'reasons: {after}\n'
        f'finetune: {a.finetune}\n'
        f'int8_shift_median: {shift["median"]:.4f} (n={shift["n"]}, '
        f'p90 {shift["p90"]:.4f})\n'
        f'int8_shift_reasons: {bad}\n'
        f'nms_score_th: {a.nms_score_th}\n')

    hef = out / f'{a.model}.hef'
    hef.write_bytes(runner.compile())
    print(f'[hailo] wrote {hef} ({hef.stat().st_size / 1e6:.1f} MB)')
    # The checksum ties this record to ONE artifact: the vehicle's copy is
    # checked against it (`md5sum ~/hailo_models/<model>.hef`), because a HEF
    # rebuilt with the same name is otherwise indistinguishable from the old.
    with (out / f'{a.model}.hef.provenance.txt').open('a') as fh:
        fh.write(f'hef_md5: {hashlib.md5(hef.read_bytes()).hexdigest()}\n')

    # A HEF that compiles is not a result. The threshold is the reason this
    # was run, so verify it off the artifact rather than trusting the request.
    print(f'\n[hailo] VERIFY before deploying -- a compile that succeeded '
          f'proves nothing about the number you asked for:\n'
          f'  hailortcli parse-hef {hef}\n'
          f'  expect: Score threshold: {a.nms_score_th:.3f}   '
          f'Classes: {len(names)}\n'
          f'  then re-run the conf sweep ON THE HEF, since every bar in '
          f'measured-bars.md section 1 was taken on the ONNX path.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
