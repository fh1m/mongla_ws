"""Every /dev/mongla_cam_* a profile opens is a name the udev rules make.

A profile naming a link nothing creates falls through to an integer index or
to nothing at all, and the graph comes up looking right: this has happened
twice (a by-path link the distro never makes, and a port that matched no
device). Identical units (the DECXIN pair: same model, same serial) can only
be told apart by port, so their lines must match on ID_PATH as well.
"""
import pathlib
import re

from mongla_vision.config import CAMERA_PROFILES

RULES = (pathlib.Path(__file__).resolve().parents[3]
         / 'kutum' / 'system' / 'udev' / '99-mongla-cameras.rules')


def _active_lines():
    return [ln for ln in RULES.read_text().splitlines()
            if ln.strip() and not ln.lstrip().startswith('#')]


def _made_names():
    return {m for ln in _active_lines() for m in re.findall(r'SYMLINK\+="([^"]+)"', ln)}


def test_every_profile_link_is_made_by_the_rules():
    made = _made_names()
    wanted = {p['device_path'][len('/dev/'):] for p in CAMERA_PROFILES.values()
              if str(p.get('device_path', '')).startswith('/dev/mongla_cam_')}
    assert wanted, 'no profile opens a mongla_cam name: the test has nothing to check'
    assert wanted <= made, f'profiles open names no rule makes: {sorted(wanted - made)}'


def test_each_name_has_one_rule():
    lines = [re.findall(r'SYMLINK\+="([^"]+)"', ln) for ln in _active_lines()]
    names = [n for found in lines for n in found]
    assert len(names) == len(set(names)), f'a name is claimed by two rules: {names}'


def test_the_identical_pair_is_told_apart_by_port():
    for ln in _active_lines():
        if 'DECXIN_CAMERA' in ln:
            assert 'ID_PATH' in ln, f'two identical DECXINs cannot be named by model alone: {ln}'
