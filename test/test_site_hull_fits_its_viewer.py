"""The hull the site ships is one the site's viewer can take apart, and read.

The viewer's shader keeps one explode direction per CAD body in a fixed
uniform array. With 64 slots and a 72-body hull, the table was padded to 64
and eight bodies stayed put while the rest flew apart, with no error anywhere.

Version 5 of the container stores each index as `next - index` over vertices
numbered in first-use order (pack_hull.py). A file not in that order decodes to
indices that are wrong, not out of range, so the order is checked here.
"""
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools' / 'site'))

import pack_hull  # noqa: E402


def _header(b):
    assert b[:4] == b'MGLA'
    version, idx_bytes, nv, nt = struct.unpack_from('<HHII', b, 4)
    parts = struct.unpack_from('<H', b, 32)[0]
    return version, idx_bytes, nv, nt, parts


def test_every_body_in_the_shipped_hull_has_a_slot_in_the_viewer():
    assert _header(pack_hull.DEFAULT_OUT.read_bytes())[4] <= pack_hull.viewer_max_parts()


def test_the_viewer_pads_to_its_own_limit_not_a_number_of_its_own():
    text = pack_hull.VIEWER.read_text()
    assert 'Float32Array(MAX_PARTS * 3)' in text
    assert 'Float32Array(64' not in text


def test_the_shipped_hull_is_exactly_as_long_as_the_viewer_reads():
    b = pack_hull.DEFAULT_OUT.read_bytes()
    version, idx_bytes, nv, nt, parts = _header(b)
    assert version == 5, 'the shipped hull is the gzip-friendly layout'
    off = 34 + parts * 12 + nv * (6 + 3 + 1 + 3)
    assert len(b) == off + nt * 3 * 4


def test_the_shipped_indices_decode_to_every_vertex_in_first_use_order():
    b = pack_hull.DEFAULT_OUT.read_bytes()
    _, _, nv, nt, parts = _header(b)
    off = 34 + parts * 12 + nv * 13
    code = np.frombuffer(b, 'u1', nt * 12, off).reshape(4, -1).T.copy().view('<u4').ravel()
    idx = pack_hull.decode_indices(code)
    assert idx.min() >= 0 and idx.max() < nv
    first = np.unique(idx, return_index=True)[1]
    assert np.all(np.diff(first) > 0), 'vertices are not numbered by first use'


@pytest.mark.parametrize('seed', range(3))
def test_the_index_code_round_trips(seed):
    rng = np.random.default_rng(seed)
    faces = rng.integers(0, 500, size=(2000, 3))
    order = pack_hull.first_use_order(faces, 500)
    renumber = np.empty(500, np.int64)
    renumber[order] = np.arange(500)
    ordered = renumber[faces]
    assert np.array_equal(pack_hull.decode_indices(pack_hull.index_codes(ordered)),
                          ordered.ravel())
    assert np.array_equal(order[ordered], faces), 'renumbering lost a vertex'


def test_out_of_order_faces_are_refused():
    with pytest.raises(ValueError):
        pack_hull.index_codes(np.array([[0, 2, 1]]))
