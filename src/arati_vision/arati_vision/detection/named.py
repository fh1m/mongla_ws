"""Which colour a flare or a drum is, named after the detector has found it.

The detector finds a prop by its shape: it learnt "flare" and "drum" from every public set, and most
of those name no colour, or name it in one pool only. What colour it is a small reader says, from the
box and the water beside it (`training/hue.py` makes it, and says how well it does). The two together
answer with the stack's own class names, so no mission, course or tracker knows that there are two.

A sidecar turns it on:

    names: {0: gate, 1: flare, 2: flare_orange, 3: drum, 4: ball}
    colours: hue.onnx                                     # beside the sidecar
    calls: {gate: [final_gate, qual_gate], flare_orange: orange_flare}

A name in `calls` becomes that one; of several, the first the mission asked for. A flare or a drum
becomes `flare_red`, `drum_blue`. One look can be wrong, and a name that changes makes a new prop of
an old one, so each prop keeps the mean of its looks, and its name until another is plainly better.
While no colour is likely enough it is `flare` or `drum`: nobody is told a colour that was not seen.

The reader may also say that a flare is none of the three. Beyond 7 m the detector calls the orange flare a flare, and up close a gate's
post: asked for a colour alone the reader named them red, yellow and blue (measured-bars 175, 176). Such a one stays a `flare`, which no
mission asks for. It is not called orange: yellow is near to that, and a yellow flare must not become one never to be touched.
"""
from pathlib import Path

import cv2
import numpy as np

from .detector import Detector

COLOURS = ('red', 'yellow', 'blue', 'none')     # none: the orange flare from afar, or the post of a gate
NONE = COLOURS.index('none')
MAY = {'flare': (1, 1, 1, 1), 'drum': (1, 0, 1, 0)}     # what the rules allow: drums are red or blue
SURELY_NONE = 0.8                               # the mean look for `none` at which it gets no colour, however likely one is among the three
SIDE = 48                                       # pixels of the crop the reader was taught on
FORGETS = 0.9                                   # what a look still weighs one look later: about the last ten count
LIKELY = 0.6                                    # the mean look a colour needs before it is named
BETTER = 0.2                                    # and what another must lead by to take the name over
LOST = 15                                       # pictures without it before a prop is forgotten


def cut(frame, box):
    """The box and as much again round it, SIDE by SIDE. `box` in pixels. None off the picture."""
    x0, y0, x1, y1 = box
    w, h = max(x1 - x0, 3.0), max(y1 - y0, 3.0)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    w, h = 2.0 * w, 1.3 * h
    x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
    m = np.float32([[SIDE / (x1 - x0), 0, -x0 * SIDE / (x1 - x0)], [0, SIDE / (y1 - y0), -y0 * SIDE / (y1 - y0)]])
    if x1 <= 0 or y1 <= 0 or x0 >= frame.shape[1] or y0 >= frame.shape[0]:
        return None
    # Shrunk by averaging first: taking every tenth pixel of a big drum would sample its glints.
    by = max(1, int(min(x1 - x0, y1 - y0) / SIDE))
    if by > 1:
        a, b = (max(0, int(v)) for v in (x0, y0))
        part = frame[b:max(b + 1, int(np.ceil(y1))), a:max(a + 1, int(np.ceil(x1)))]
        small = cv2.resize(part, (max(1, part.shape[1] // by), max(1, part.shape[0] // by)), interpolation=cv2.INTER_AREA)
        m = m @ np.array([[part.shape[1] / small.shape[1], 0, a], [0, part.shape[0] / small.shape[0], b], [0, 0, 1]])
        frame = small
    return cv2.warpAffine(frame, m.astype(np.float32), (SIDE, SIDE), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


class Hue:
    """`Hue(path)(frame, [(kind, box in pixels)])` -> for each, how likely each of COLOURS is; None unread."""

    def __init__(self, path):
        import onnxruntime
        o = onnxruntime.SessionOptions()
        o.intra_op_num_threads = 1              # 0.1 ms a prop: more threads would only take cores from the rest
        self._net = onnxruntime.InferenceSession(str(path), o, providers=['CPUExecutionProvider'])

    def __call__(self, frame, props) -> list:
        crops = [cut(frame, box) for _, box in props]
        at = [k for k, c in enumerate(crops) if c is not None]
        out = [None] * len(props)
        if at:
            x = np.stack([crops[k] for k in at]).transpose(0, 3, 1, 2).astype(np.float32) / 255.0
            for k, row in zip(at, self._net.run(None, {'crop': x})[0]):
                row = np.where(np.array(MAY[props[k][0]]) > 0, row, -1e4)
                p = np.exp(row - row.max())
                out[k] = p / p.sum()
        return out


class _Prop:
    """One prop's looks so far."""

    def __init__(self, kind):
        self.kind, self.sum, self.weight, self.name, self.missed = kind, np.zeros(len(COLOURS)), 0.0, None, 0

    def look(self, p, box):
        self.box, self.missed = box, 0
        if p is not None:
            self.sum, self.weight = self.sum * FORGETS + p, self.weight * FORGETS + 1.0
        if not self.weight:
            return
        mean = self.sum / self.weight
        if mean[NONE] >= SURELY_NONE:
            self.name = None
            return
        mean = mean[:NONE] / max(1e-9, 1.0 - mean[NONE])            # which of the three, if it is one
        best = int(mean.argmax())
        if mean[best] >= LIKELY and (self.name is None or mean[best] - mean[self.name] > BETTER):
            self.name = best

    def apart(self, box) -> float:
        """How far `box` is from where it was, in its own size: 1 and over is another prop."""
        a, b = self.box, box
        w, h = max(a[2] - a[0], b[2] - b[0]), max(a[3] - a[1], b[3] - b[1])
        # A flare is a few px wide and moves more than that between two pictures, so its height counts too.
        return max(abs(a[0] + a[2] - b[0] - b[2]) / 2 / (w + 0.15 * h), abs(a[1] + a[3] - b[1] - b[3]) / 2 / (0.5 * h + 1.0))


class NamedDetector(Detector):
    """A detector of shapes and the reader of colours, together one detector with the stack's names."""

    def __init__(self, inner, reader, calls=None, class_allowlist=None):
        self._inner, self._read, self._props = inner, reader, []
        self._calls = {k: [v] if isinstance(v, str) else list(v) for k, v in (calls or {}).items()}
        says = []
        for kind in inner.class_names():
            says += self._calls.get(kind) or [kind]
            says += [f'{kind}_{c}' for c, may in zip(COLOURS, MAY.get(kind, ())) if may and c != 'none']
        self._names = dict(enumerate(dict.fromkeys(says)))
        self._id = {n: i for i, n in self._names.items()}
        self._asked = None
        self.update_allowlist(class_allowlist)

    def __getattr__(self, name):                # what this class does not change is the detector's own
        if name == '_inner':
            raise AttributeError(name)
        return getattr(self._inner, name)

    @property
    def name(self):
        return self._inner.name

    def is_ready(self) -> bool:
        return self._inner.is_ready()

    def acting_conf(self) -> float:
        return self._inner.acting_conf()

    def close(self) -> None:
        self._inner.close()

    def _kind_of(self, name):
        for kind in self._inner.class_names():
            if name == kind or name in self._calls.get(kind, ()) or kind in MAY and name in [f'{kind}_{c}' for c in COLOURS]:
                return kind
        return None

    def update_allowlist(self, class_allowlist) -> None:
        """Names of the stack. The detector is asked for the shapes behind them; an unknown one it reports itself."""
        asked = {str(c).strip().lower() for c in class_allowlist or () if str(c).strip()}
        kinds = [self._kind_of(c) or c for c in asked]
        known = {c for c in asked if self._kind_of(c)}
        self._asked = known or None             # none known: everything, as `allow_ids_for` does, and it says so
        self._inner.update_allowlist(kinds or None)

    def _called(self, kind) -> str:
        to = self._calls.get(kind) or [kind]
        return next((c for c in to if self._asked and c in self._asked), to[0])

    def infer(self, frame_bgr):
        found = self._inner.infer(frame_bgr)
        coloured = [d for d in found if d.class_name in MAY]
        for d, p in zip(coloured, self._read(frame_bgr, [(d.class_name, d.xyxy) for d in coloured]) if coloured else ()):
            d.class_name = self._name(d, p)
        for prop in self._props:
            prop.missed += 1
        self._props = [p for p in self._props if p.missed <= LOST]
        out = []
        for d in found:
            d.class_name = self._called(d.class_name)
            d.class_id = self._id.get(d.class_name, d.class_id)
            if self._asked is None or d.class_name in self._asked:
                out.append(d)
        return out

    def _name(self, d, p) -> str:
        near = [(prop.apart(d.xyxy), prop) for prop in self._props if prop.kind == d.class_name and prop.missed]
        apart, prop = min(near, key=lambda x: x[0], default=(9.0, None))
        if apart >= 1.0:
            prop = _Prop(d.class_name)
            self._props.append(prop)
        prop.look(p, d.xyxy)
        return d.class_name if prop.name is None else f'{d.class_name}_{COLOURS[prop.name]}'


def with_colours(make, model_path, class_allowlist=None):
    """`make(allowlist)`, with the colour reader its sidecar names, if any. One named and absent is refused."""
    import yaml
    sidecar = Path(model_path).with_suffix('.yaml')
    says = (yaml.safe_load(sidecar.read_text()) if sidecar.exists() else None) or {}
    if not says.get('colours'):
        return make(class_allowlist)
    reader = sidecar.with_name(says['colours'])
    if not reader.exists():
        raise FileNotFoundError(f'{sidecar.name} names the colour reader {reader.name}, which is not beside it: '
                                f'every flare and drum would come without a colour')
    return NamedDetector(make(None), Hue(reader), says.get('calls'), class_allowlist)
