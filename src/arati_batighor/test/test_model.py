"""The hull Kutum hands to the 3D scene is the CAD, in the body frame, nose forward."""
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from arati_batighor import model

_ROOT = Path(__file__).resolve().parents[3]
HULL = _ROOT / 'docs' / 'assets' / 'cad' / 'hull.arti'
GEOMETRY = _ROOT / 'src' / 'arati_control' / 'config' / 'hull_geometry.yaml'
THRUSTERS = model.thrusters(GEOMETRY)


def test_the_hull_is_the_cads_size_along_the_body_axes():
    """702 x 409.6 x 171.1 mm (`hull_geometry.yaml` envelope of the shell
    hull, the mesh that is drawn): long along x, the width across y, the height
    down z. A wrong axis swap fails here."""
    import yaml
    vx, vy, vz = yaml.safe_load(GEOMETRY.read_text())['envelope_mm']['shell']
    pos, _, idx = model.load(HULL)
    ext = (pos.max(0) - pos.min(0)) * 1000.0
    assert abs(ext[0] - vz) < 2.0, ext
    assert abs(ext[1] - vx) < 2.0, ext
    assert abs(ext[2] - vy) < 2.0, ext
    assert idx.max() < len(pos)


def test_the_mesh_and_the_thrusters_share_an_origin():
    """Both are about the hull axis at mid-length: the mesh is centred on it
    along the length, and every thruster hub falls inside the drawn hull. A
    mesh exported about another origin would draw the thrusters beside it."""
    pos, _, _ = model.load(HULL)
    lo, hi = pos.min(0), pos.max(0)
    assert abs(lo[0] + hi[0]) < 0.002, (lo, hi)
    for name, p, _ in THRUSTERS:
        b = np.array(model.cad_to_body(p))
        assert (lo - 0.001 <= b).all() and (b <= hi + 0.001).all(), name


def test_the_nose_is_forward():
    """The axial unit is a pusher at the stern (frame 4, `hull_geometry.yaml`
    `frame.bow`): in the body frame it is at -x, inside the hull's own length,
    on the centreline, so the nose is the other end."""
    axial = dict((n, p) for n, p, _ in THRUSTERS)['axial']
    x, y, z = model.cad_to_body(axial)
    pos, _, _ = model.load(HULL)
    assert pos[:, 0].min() <= x < -0.3 and abs(y) < 1e-6 and abs(z) < 1e-3


def test_the_map_is_the_one_the_geometry_file_states():
    """One truth: the bow and starboard written in `hull_geometry.yaml`."""
    import yaml
    frame = yaml.safe_load(GEOMETRY.read_text())['frame']
    axis = {'+x': (1, 0, 0), '-x': (-1, 0, 0), '+z': (0, 0, 1), '-z': (0, 0, -1)}
    assert model.cad_to_body(axis[frame['bow']]) == (1, 0, 0)
    assert model.cad_to_body(axis[frame['starboard']]) == (0, 1, 0)
    assert model.cad_to_body((0, 1, 0)) == (0, 0, -1)


def test_the_frame_change_is_a_rotation_not_a_mirror():
    m = np.array([model.cad_to_body(e) for e in np.eye(3)]).T
    assert abs(np.linalg.det(m) - 1) < 1e-9


def test_every_triangle_lands_in_exactly_one_livery_mesh():
    _, _, idx = model.load(HULL)
    out = model.meshes(HULL)
    counts = {n: struct.unpack_from('<I', b, 80)[0] for n, b in out.items()}
    assert sum(counts.values()) == len(idx)
    for n, b in out.items():
        assert len(b) == 84 + 50 * counts[n], n
    assert counts['fairing'] > 0                     # the red the hull is built in


def test_the_urdf_hangs_the_meshes_and_every_thruster_on_the_body_frame():
    names = sorted(model.meshes(HULL))
    root = ET.fromstring(model.urdf(names, THRUSTERS))
    links = root.findall('link')
    assert [ln.get('name') for ln in links] == ['arati']         # frames.BODY
    meshes = [m.get('filename') for m in root.iter('mesh')]
    assert meshes == [f'hull-{n}.stl' for n in names]          # beside the URDF
    visuals = {v.get('name') for v in root.iter('visual')}
    assert {n for n, _, _ in THRUSTERS} <= visuals


def test_the_body_frame_name_is_the_localizations():
    from arati_localization import frames
    assert frames.BODY == 'arati'


def test_every_mesh_the_urdf_names_is_served_beside_it(tmp_path):
    import shutil
    shutil.copy(HULL, tmp_path / 'hull.arti')
    shutil.copy(GEOMETRY, tmp_path / 'hull_geometry.yaml')
    out = model.files(tmp_path / 'hull.arti')
    root = ET.fromstring(out['arati.urdf'])
    assert {m.get('filename') for m in root.iter('mesh')} | {'arati.urdf'} == set(out)


def test_the_thrusters_drawn_are_the_measured_seven():
    """Read from the measured file; the allocator's mirror must agree with it
    (test_geometric_allocation.py), so this is the same seven."""
    from arati_control.geometric_allocation import THRUSTERS as MIRROR
    assert [(n, p, a) for n, p, a in THRUSTERS] == \
        [(n, tuple(map(float, p)), tuple(map(float, a))) for n, p, a in MIRROR]
