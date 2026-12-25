"""The detector finds the prop, the reader names its colour, and a mission sees one detector (`detection/named.py`)."""
import numpy as np
import pytest

from arati_vision.detection.detector import Detection, Detector, allow_ids_for
from arati_vision.detection.named import COLOURS, LOST, NamedDetector, cut, with_colours

FRAME = np.zeros((720, 1280, 3), np.uint8)
CALLS = {'gate': ['final_gate', 'qual_gate'], 'flare_orange': 'orange_flare'}


class Shapes(Detector):
    """A detector that answers with what the test puts before it."""

    def __init__(self):
        self._names = {0: 'gate', 1: 'flare', 2: 'flare_orange', 3: 'drum', 4: 'ball'}
        self.sees, self.ids = [], None

    def update_allowlist(self, names):
        self.ids = allow_ids_for(self._names, names)

    def update_conf(self, conf):
        self.conf = conf

    def infer(self, frame):
        got = [Detection(i, self._names[i], 0.8, box) for i, box in self.sees]
        return [d for d in got if self.ids is None or d.class_id in self.ids]


def built(looks, allow=None):
    """The two together; `looks` gives, for each box, how likely each colour is."""
    shapes = Shapes()
    return shapes, NamedDetector(shapes, lambda frame, props: [np.array(looks(kind, box), float) for kind, box in props], CALLS, allow)


def names(det):
    return [d.class_name for d in det.infer(FRAME)]


def test_the_stack_hears_its_own_names():
    shapes, det = built(lambda kind, box: (0.9, 0.05, 0.05) if box[0] < 600 else (0.1, 0.0, 0.9))
    shapes.sees = [(0, (0, 0, 300, 300)), (1, (100, 0, 110, 300)), (2, (700, 0, 720, 300)), (3, (800, 0, 900, 50))]
    assert names(det) == ['final_gate', 'flare_red', 'orange_flare', 'drum_blue']
    assert {'final_gate', 'qual_gate', 'orange_flare', 'flare_yellow', 'drum_red', 'ball'} <= set(det.class_names())
    assert 'drum_yellow' not in det.class_names()               # the rules have none


def test_one_bad_look_does_not_rename_a_prop_and_many_do():
    now = [0.9, 0.05, 0.05]
    shapes, det = built(lambda kind, box: now)
    shapes.sees = [(1, (100, 0, 110, 300))]
    for _ in range(10):
        assert names(det) == ['flare_red']
    now[:] = [0.0, 1.0, 0.0]
    assert names(det) == ['flare_red']
    for _ in range(15):
        last = names(det)
    assert last == ['flare_yellow']


def test_no_colour_is_named_that_was_not_seen():
    shapes, det = built(lambda kind, box: (0.4, 0.3, 0.3))
    shapes.sees = [(1, (100, 0, 110, 300))]
    assert names(det) == ['flare']


def test_two_flares_side_by_side_keep_their_own():
    shapes, det = built(lambda kind, box: (1, 0, 0) if box[0] < 400 else (0, 0, 1))
    for k in range(30):                                         # the hull turns: both move 8 px a picture
        shapes.sees = [(1, (400 - 8 * k - 60, 0, 410 - 8 * k - 60, 300)), (1, (640 - 8 * k, 0, 650 - 8 * k, 300))][::(-1) ** k]
        # The reader is asked by place, so once the second is left of 400 it would be read red: only memory holds it.
        if k == 29:
            break
        got = {d.class_name for d in det.infer(FRAME)}
        assert got == {'flare_red', 'flare_blue'}, k


def test_a_prop_long_gone_is_not_remembered():
    now = [1, 0, 0]
    shapes, det = built(lambda kind, box: now)
    shapes.sees = [(1, (100, 0, 110, 300))]
    names(det)
    shapes.sees = []
    for _ in range(LOST + 1):
        names(det)
    now[:] = [0, 0, 1]
    shapes.sees = [(1, (100, 0, 110, 300))]
    assert names(det) == ['flare_blue']


@pytest.mark.parametrize('asked, seen', [
    (['flare_red'], ['flare_red']), (['orange_flare', 'drum_blue'], ['orange_flare', 'drum_blue']),
    (['qual_gate'], ['qual_gate']), (None, ['final_gate', 'flare_red', 'orange_flare', 'drum_blue']),
    (['no_such_thing'], ['final_gate', 'flare_red', 'orange_flare', 'drum_blue'])])
def test_an_allowlist_is_in_the_stacks_names(asked, seen):
    shapes, det = built(lambda kind, box: (0.9, 0.05, 0.05) if box[0] < 600 else (0.1, 0.0, 0.9), asked)
    shapes.sees = [(0, (0, 0, 300, 300)), (1, (100, 0, 110, 300)), (2, (700, 0, 720, 300)), (3, (800, 0, 900, 50))]
    assert names(det) == seen
    det.update_allowlist(None)
    assert len(names(det)) == 4


def test_what_it_does_not_change_is_the_detectors_own():
    shapes, det = built(lambda kind, box: (1, 0, 0))
    det.update_conf(0.3)
    assert shapes.conf == 0.3
    with pytest.raises(AttributeError):
        det.set_masks


def test_a_sidecar_that_names_an_absent_reader_is_refused(tmp_path):
    (tmp_path / 'm.yaml').write_text('names: {0: flare}\ncolours: hue.onnx\n')
    with pytest.raises(FileNotFoundError, match='hue.onnx'):
        with_colours(lambda allow: Shapes(), tmp_path / 'm.hef')
    (tmp_path / 'm.yaml').write_text('names: {0: flare}\n')
    assert type(with_colours(lambda allow: Shapes(), tmp_path / 'm.hef')) is Shapes


def test_the_crop_holds_the_prop_and_the_water_beside_it():
    frame = np.full((720, 1280, 3), (200, 120, 40), np.uint8)
    frame[100:400, 300:306] = (30, 30, 220)
    got = cut(frame, (300, 100, 306, 400)).astype(int)
    assert abs(got[24, 24] - (30, 30, 220)).max() < 12 and abs(got[24, 2] - (200, 120, 40)).max() < 12
    assert cut(frame, (1400, 0, 1420, 50)) is None and len(COLOURS) == 3
