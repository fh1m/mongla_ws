"""Every shipped mission that arms comes up and disarms, as its dry run sees it.

task_full_2026 ended stop, disarm: the full run never surfaced (found by a dry
run of every mission on Kutum, 2026-12-18). The dry run's own checks are the
rule; this runs them over every mission the package ships.
"""
from mongla_planner import dry_run
from mongla_planner.mission import discover

SHIPPED_ONLY = 'mongla_planner/missions/'


def _endings(name, fn):
    lines = []
    dry_run.run(name, fn, countdown=0, out=lines.append)
    if any('a dry run stops there' in line for line in lines):
        return []        # it needs the cameras: the dry run never reaches its ending
    return [line for line in lines
            if 'never calls surface' in line or 'ends armed' in line or 'after surface' in line]


def _lines(name, fn):
    lines = []
    dry_run.run(name, fn, countdown=0, out=lines.append)
    return lines


def test_every_shipped_mission_that_arms_surfaces_and_disarms():
    found = {n: f for n, f in discover().items() if SHIPPED_ONLY in (f.__code__.co_filename or '')}
    assert 'task_full_2026' in found and 'pool_route' in found, sorted(found)
    bad = {n: e for n, f in sorted(found.items()) if (e := _endings(n, f))}
    assert not bad, bad
    judged = [n for n in found if not any('stops there' in x for x in _lines(n, found[n]))]
    assert {'task_full_2026', 'pool_route', 'wet_verbs'} <= set(judged), judged
