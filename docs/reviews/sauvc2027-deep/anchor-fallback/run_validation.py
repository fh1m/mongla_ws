#!/usr/bin/env python3
"""Reproduce this bounded audit against three caller-supplied checkouts."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--main', required=True, type=Path)
    parser.add_argument('--recovered', required=True, type=Path)
    parser.add_argument('--patched', required=True, type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--pytest-deps', type=Path,
                        help='optional directory containing pytest dependencies')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    test = Path(__file__).with_name('test_anchor_model_fallback.py')
    runs = {}
    for name, repo, expected_failures in (
        ('main', args.main, 4),
        ('recovered508', args.recovered, 4),
        ('patched', args.patched, 0),
    ):
        repo = repo.resolve()
        env = os.environ.copy()
        env['PYTHONPATH'] = os.pathsep.join([
            str(repo / 'src/mongla_vision'),
            str(repo / 'src/mongla_runtime')])
        completed = subprocess.run([sys.executable, str(test), '-v'],
                                   cwd=repo, env=env, text=True,
                                   capture_output=True, check=False)
        output = completed.stdout + completed.stderr
        log = name + '.log'
        (args.output_dir / log).write_text(output)
        failed_names = re.findall(r'^(test_\S+).*\.\.\. FAIL$', output,
                                  flags=re.MULTILINE)
        source = repo / 'src/mongla_vision/mongla_vision/lock_setup.py'
        head = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=repo,
                              text=True, capture_output=True, check=True)
        expected = (completed.returncode == int(expected_failures > 0)
                    and len(failed_names) == expected_failures
                    and 'Ran 10 tests' in output
                    and '... ERROR' not in output)
        runs[name] = {
            'head': head.stdout.strip(),
            'lock_setup_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
            'returncode': completed.returncode,
            'expected_failures': expected_failures,
            'observed_failure_names': failed_names,
            'matches_expected_result': expected,
            'log': log,
        }
    env = os.environ.copy()
    repo = args.patched.resolve()
    paths = [str(repo / 'src/mongla_vision'), str(repo / 'src/mongla_runtime')]
    if args.pytest_deps:
        paths.append(str(args.pytest_deps.resolve()))
    env['PYTHONPATH'] = os.pathsep.join(paths)
    related = subprocess.run([
        sys.executable, '-m', 'pytest', '-q', str(test),
        'src/mongla_vision/test/test_lock_ladder_is_wired_and_consumed.py',
        'src/mongla_vision/test/test_lock_node_methods_exist.py',
    ], cwd=repo, env=env, text=True, capture_output=True, check=False)
    (args.output_dir / 'related_pytest.log').write_text(
        related.stdout + related.stderr)
    result = {
        'python': sys.version,
        'test_sha256': hashlib.sha256(test.read_bytes()).hexdigest(),
        'runs': runs,
        'related_pytest_returncode': related.returncode,
        'related_pytest_log': 'related_pytest.log',
        'all_expected_results': (all(r['matches_expected_result']
                                     for r in runs.values())
                                 and related.returncode == 0),
        'boundary': 'Model constructors and bank stubbed; actual builder, '
                    'filesystem globbing and backend choice executed. No hardware.',
    }
    (args.output_dir / 'verification.json').write_text(
        json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    return 0 if result['all_expected_results'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
