"""Which firmware is on the board, by its own build identity, matched to a CI manifest.

The board reports a 128-bit build identity (identity schema 1, firmware
77f963d): the first half of its ELF SHA-256. An identity proves nothing on its
own; only a match against a clean CI build manifest names the source commit
and the build profile. Anything else stays unverified, and says why.
"""
import json
from types import SimpleNamespace

import pytest

from mongla_manager import firmware_manifest as fm
from mongla_manager import srot_format as sfmt

ID = bytes.fromhex('95c1997050ce0fca661522392cc215eb')


def _av(schema=1, ident=ID):
    return SimpleNamespace(os_sw_version=schema, middleware_sw_version=16,
                           flight_sw_version=131072,
                           flight_custom_version=list(b'HENGLA\x00\x00'),
                           middleware_custom_version=list(ident[:8]),
                           os_custom_version=list(ident[8:]))


# The identity half of a real CI manifest: the build that was in the water on
# 2026-12-14 (srot-control-board run 49265412780).
REAL = {'manifest_schema': 1, 'component': 'hengla', 'identity_schema': 1,
        'build_id': '0c7240e5706cd892c529729ea3cea0de',
        'identity_algorithm': 'elf-sha256-prefix128',
        'elf_sha256': '0c7240e5706cd892c529729ea3cea0de712b9a5f6627899bc1abb4b35fa61f8f',
        'compatibility_revision': 20,
        'source': {'commit': '6135a88080ed731e6668164f7e468f5356e33302',
                   'tree': '915cdcc409e4e865efed37356bb0ce46287e175f',
                   'dirty': False, 'patched': False},
        'profile': 'esp32-mongla7-fused-distance'}


def _manifest(tmp_path, build_id=ID.hex(), **over):
    m = dict(REAL, build_id=build_id, elf_sha256=build_id + 'ab' * 16)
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
    assert got['commit'] == REAL['source']['commit']
    assert got['profile'] == 'esp32-mongla7-fused-distance'


def test_an_identity_no_manifest_knows_is_unverified_and_says_so(tmp_path):
    got = fm.verify(sfmt.reported_firmware_identity(_av()),
                    fm.load(_manifest(tmp_path, build_id='4c351986fbf93bd5d1a129b4ba600ae9')))
    assert got['verified'] is False and 'no trusted manifest' in got['reason']


def test_a_board_that_sends_no_identity_is_unverified(tmp_path):
    got = fm.verify(sfmt.reported_firmware_identity(_av(schema=0)), fm.load(_manifest(tmp_path)))
    assert got['verified'] is False and 'sends no build identity' in got['reason']


def test_dirty_patched_or_pico_manifests_are_not_trusted(tmp_path):
    for over in ({'source': dict(REAL['source'], dirty=True)},
                 {'source': dict(REAL['source'], patched=True)},
                 {'component': 'pico'}, {'identity_schema': 2}):
        d = tmp_path / str(len(list(tmp_path.iterdir())))
        d.mkdir()
        assert fm.load(_manifest(d, **over)) == {}, over


def test_an_unreadable_manifest_is_skipped_not_fatal(tmp_path):
    (tmp_path / 'broken.json').write_text('{not json')
    assert fm.load(_manifest(tmp_path)) and fm.load(tmp_path / 'absent') == {}


def test_the_firmwares_own_manifest_is_trusted():
    assert fm.why_untrusted(REAL) == ''


SRC = REAL['source']


@pytest.mark.parametrize('over', [
    {'source': ['damaged']}, {'source': 'x'}, {'source': None}, {'source': {}},
    {'source': {'dirty': False, 'patched': False}},                 # no provenance
    {'source': dict(SRC, commit='6135a88')},                        # a short hash
    {'source': dict(SRC, tree=None)}, {'source': dict(SRC, dirty=0)},
    {'profile': None}, {'profile': ' '}, {'profile': ['x']},
    {'identity_algorithm': 'gnu-linker-sha1-prefix128'},            # the Pico's
    {'elf_sha256': 'ff' * 32}, {'elf_sha256': None}, {'build_id': ['x']},
    {'build_id': 'z' * 32}, {'manifest_schema': [1]},
])
def test_a_damaged_or_partial_manifest_is_refused_with_a_reason(over):
    assert fm.why_untrusted(dict(REAL, **over))


def test_connect_survives_a_damaged_file_and_names_it(tmp_path, monkeypatch):
    """`source: ["damaged"]` used to raise out of `connect` (GitHub #710)."""
    monkeypatch.setenv(fm.ENV, str(tmp_path))
    _manifest(tmp_path, source=['damaged'])
    (tmp_path / 'cut.json').write_text('{"build_id": ')
    (tmp_path / 'list.json').write_text('[1]')
    line = fm.describe(sfmt.reported_firmware_identity(_av()))
    assert 'unverified' in line and 'cut.json: unreadable' in line
    assert 'no source record' in line and 'list.json: not a JSON object' in line
