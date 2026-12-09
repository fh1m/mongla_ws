"""Which firmware is on the board, by its own build identity, matched to a CI manifest.

The board reports a 128-bit build identity (identity schema 1, firmware
77f963d): the first half of its ELF SHA-256. An identity proves nothing on its
own; only a match against a clean CI build manifest names the source commit
and the build profile. Anything else stays unverified, and says why.
"""
import json
from types import SimpleNamespace

from mongla_manager import firmware_manifest as fm
from mongla_manager import srot_format as sfmt

ID = bytes.fromhex('95c1997050ce0fca661522392cc215eb')


def _av(schema=1, ident=ID):
    return SimpleNamespace(os_sw_version=schema, middleware_sw_version=16,
                           flight_sw_version=131072,
                           flight_custom_version=list(b'HENGLA\x00\x00'),
                           middleware_custom_version=list(ident[:8]),
                           os_custom_version=list(ident[8:]))


def _manifest(tmp_path, build_id=ID.hex(), **over):
    m = {'manifest_schema': 1, 'component': 'hengla', 'identity_schema': 1,
         'build_id': build_id, 'compatibility_revision': 16,
         'source': {'commit': '317988c4421f15f319fea88c66993cd0517137c3',
                    'dirty': False, 'patched': False},
         'profile': 'esp32-mongla7-fused-distance'}
    m.update(over)
    (tmp_path / f'{build_id[:8]}.json').write_text(json.dumps(m))
    return tmp_path


def test_the_identity_is_the_two_custom_fields_in_order():
    ident = sfmt.reported_firmware_identity(_av())
    assert ident['identity_schema'] == 1
    assert ident['build_id'] == ID.hex()
    assert ident['custom_tag'] == 'HENGLA'


def test_schema_zero_or_a_zero_identity_is_no_identity():
    assert sfmt.reported_firmware_identity(_av(schema=0))['build_id'] is None
    assert sfmt.reported_firmware_identity(_av(ident=bytes(16)))['build_id'] is None
    assert sfmt.reported_firmware_identity(None)['build_id'] is None


def test_a_matching_clean_manifest_names_the_commit_and_profile(tmp_path):
    got = fm.verify(sfmt.reported_firmware_identity(_av()), fm.load(_manifest(tmp_path)))
    assert got['verified'] is True
    assert got['commit'] == '317988c4421f15f319fea88c66993cd0517137c3'
    assert got['profile'] == 'esp32-mongla7-fused-distance'


def test_an_identity_no_manifest_knows_is_unverified_and_says_so(tmp_path):
    got = fm.verify(sfmt.reported_firmware_identity(_av()),
                    fm.load(_manifest(tmp_path, build_id='4c351986fbf93bd5d1a129b4ba600ae9')))
    assert got['verified'] is False and 'no trusted manifest' in got['reason']


def test_a_board_that_sends_no_identity_is_unverified(tmp_path):
    got = fm.verify(sfmt.reported_firmware_identity(_av(schema=0)), fm.load(_manifest(tmp_path)))
    assert got['verified'] is False and 'sends no build identity' in got['reason']


def test_dirty_patched_or_pico_manifests_are_not_trusted(tmp_path):
    for over in ({'source': {'commit': 'x', 'dirty': True, 'patched': False}},
                 {'source': {'commit': 'x', 'dirty': False, 'patched': True}},
                 {'component': 'pico'}, {'identity_schema': 2}):
        d = tmp_path / str(len(list(tmp_path.iterdir())))
        d.mkdir()
        assert fm.load(_manifest(d, **over)) == {}, over


def test_an_unreadable_manifest_is_skipped_not_fatal(tmp_path):
    (tmp_path / 'broken.json').write_text('{not json')
    assert fm.load(_manifest(tmp_path)) and fm.load(tmp_path / 'absent') == {}
