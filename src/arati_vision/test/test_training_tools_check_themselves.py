"""Every step of training/ has a self-test that can fail, and the lists it trains and judges from agree.

The steps are run by hand on the day, by whoever is there; CI is where a broken one is found.
"""
import pathlib
import subprocess
import sys

import pytest
import yaml

TRAINING = pathlib.Path(__file__).resolve().parents[3] / 'training'
STEPS = ('pack', 'fill', 'judge', 'label', 'review', 'hue', 'monitor', 'chip', 'water')


@pytest.mark.parametrize('step', STEPS)
def test_a_step_passes_its_own_test(step):
    r = subprocess.run([sys.executable, f'{step}.py', '--self-test'], cwd=TRAINING, capture_output=True, text=True, timeout=120)
    assert r.returncode == 0 and 'self-test ok' in r.stdout, r.stdout + r.stderr


def test_no_exam_is_trained_on_and_every_name_is_one_of_ours():
    mix = yaml.safe_load((TRAINING / 'mix.yaml').read_text())
    exams = yaml.safe_load((TRAINING / 'sets.yaml').read_text())['judged']
    judged = [f'{s.get("at") or s["library"]}/{w}' for s in exams.values() for w in s.get('within', [''])]
    for name, s in mix['sources'].items():
        where = s.get('at') or s['library']
        assert not any(where.startswith(j.rstrip('/')) or j.startswith(where) for j in judged), f'{name} is an exam'
        assert set(s['names'].values()) <= set(mix['classes']) | {'ignore', 'leave', 'drums'}, name


def test_an_outline_is_read_as_the_box_round_it():
    """Read as a box, an outline is a wrong box; dropped, it teaches that the prop is background (9 302 were)."""
    sys.path.insert(0, str(TRAINING.parent / 'tools/studies'))
    from pool_holdout import as_box
    c, box = as_box('3 .1 .1 .3 .1 .3 .5 .1 .5')
    assert c == 3 and [round(float(v), 6) for v in box] == [0.2, 0.3, 0.2, 0.4]
    assert as_box('3 .1 .1 .3') is None


def test_every_recipe_names_only_what_the_trainer_takes():
    book = yaml.safe_load((TRAINING / 'recipes.yaml').read_text())
    for name, r in book.items():
        assert name == 'base' or set(r) - {'why', 'water'} <= set(book['base']), name
        assert name == 'base' or r.get('why'), f'{name} asks no question'
