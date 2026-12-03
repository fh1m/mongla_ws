"""The hull the site ships is one the site's viewer can take apart.

The viewer's shader keeps one explode direction per CAD body in a fixed
uniform array. With 64 slots and a 72-body hull, the table was padded to 64
and eight bodies stayed put while the rest flew apart, with no error anywhere.
"""
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools' / 'site'))

import pack_hull  # noqa: E402


def _bodies(path: Path) -> int:
    b = path.read_bytes()
    assert b[:4] == b'MGLA'
    version = struct.unpack_from('<H', b, 4)[0]
    assert version >= 3, 'a container without part ids cannot be taken apart'
    return struct.unpack_from('<H', b, 32)[0]


def test_every_body_in_the_shipped_hull_has_a_slot_in_the_viewer():
    assert _bodies(pack_hull.DEFAULT_OUT) <= pack_hull.viewer_max_parts()


def test_the_viewer_pads_to_its_own_limit_not_a_number_of_its_own():
    text = pack_hull.VIEWER.read_text()
    assert 'Float32Array(MAX_PARTS * 3)' in text
    assert 'Float32Array(64' not in text


def test_the_index_block_starts_where_a_typed_array_can_read_it():
    """A Uint32Array must start on a multiple of 4. Three bytes of normal per
    vertex put the index block anywhere, and the page then shows no hull."""
    b = pack_hull.DEFAULT_OUT.read_bytes()
    version, idx_bytes = struct.unpack_from('<HH', b, 4)
    nv, nt = struct.unpack_from('<II', b, 8)
    assert version >= 4, 'the shipped hull carries the CAD normals'
    parts = struct.unpack_from('<H', b, 32)[0]
    off = 34 + parts * 12 + nv * (6 + 3 + 1 + 3)
    off += -off % 4
    assert off % idx_bytes == 0
    assert len(b) == off + nt * 3 * idx_bytes, 'the container is exactly as the viewer reads it'
