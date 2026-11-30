#!/usr/bin/env python3
"""Compile pinned board variants and the Bondor radio bridge with linked evidence.

Run in an isolated build worker with PlatformIO 6.2.0 installed:
    python3 tools/ci/build_rmt_candidate.py main /tmp/rmt-main
    python3 tools/ci/build_rmt_candidate.py recovered /tmp/rmt-recovered

No upload, serial access or hardware action is performed. The result is a
compiler/linker record and explicitly does not qualify installed hardware.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from apply_firmware_candidate import MANIFEST, apply_candidate, git

ROOT = Path(__file__).resolve().parents[2]
RMT_PATCH = ROOT / 'tools/bench/control_bench/firmware_rmt_environment.patch'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('variant', choices=('main', 'recovered', 'candidate-main',
                                            'candidate-recovered', 'bridge'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--environment', choices=('esp32-rmt', 'esp32doit-devkit-v1',
                                                  'groundstation-esp32'))
    args = parser.parse_args()
    selected = args.environment or ('groundstation-esp32' if args.variant == 'bridge'
                                     else 'esp32-rmt')
    if (selected == 'groundstation-esp32') != (args.variant == 'bridge'):
        parser.error('the bridge variant requires its groundstation-esp32 environment')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    board = output / 'board'
    record = {
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'variant': args.variant, 'backend': selected,
        'hardware_qualified': False, 'build_passed': False,
        'host_candidate_commit': git(ROOT, 'rev-parse', 'HEAD'),
        'rmt_patch_sha256': (hashlib.sha256(RMT_PATCH.read_bytes()).hexdigest()
                             if args.variant != 'bridge' else None),
    }
    started = time.monotonic()
    try:
        spec = json.loads(MANIFEST.read_text())
        if args.variant == 'bridge':
            spec = {'repository': 'https://github.com/Compasless/srot-ground-station.git',
                    'base_commit': '444f29a87c4eaaa9370c56784e842e355421de2a'}
        record['board_base_commit'] = spec['base_commit']
        board.mkdir()
        git(board, 'init', '-q')
        git(board, 'fetch', '--depth=1', spec['repository'], spec['base_commit'])
        git(board, 'checkout', '--detach', 'FETCH_HEAD')
        if git(board, 'rev-parse', 'HEAD') != spec['base_commit']:
            raise ValueError('board base mismatch')
        if args.variant.endswith('recovered'):
            record['paired_candidate'] = apply_candidate(board)
        patches = [RMT_PATCH] if args.variant != 'bridge' else []
        if args.variant.startswith('candidate-'):
            base_name = args.variant.removeprefix('candidate-')
            patches += [RMT_PATCH.parent / f'output-permission-{base_name}.patch',
                        RMT_PATCH.parent / 'calibration-snapshot.patch',
                        RMT_PATCH.parent / f'rmt-driver-{base_name}.patch']
            if base_name == 'main':
                patches.append(RMT_PATCH.parent / 'cold-zero-main.patch')
        record['proposal_patches'] = {}
        for patch in patches:
            record['proposal_patches'][patch.name] = hashlib.sha256(patch.read_bytes()).hexdigest()
            git(board, 'apply', '--check', '--index', str(patch))
            git(board, 'apply', '--index', str(patch))
        record['source_tree'] = git(board, 'write-tree')
        if args.variant.startswith('candidate-'):
            proposal = json.loads((RMT_PATCH.parent / 'FIRMWARE_QUALIFICATION.json').read_text())
            expected = proposal['final_composed_trees'][base_name]
            if record['source_tree'] != expected:
                raise ValueError(f'composed candidate tree mismatch: expected {expected}')
            record['expected_source_tree_verified'] = expected
            with (output / 'native-tests.txt').open('w') as native:
                for test in ('run.py', 'run_calibration.py', 'run_rmt.py'):
                    result = subprocess.run([sys.executable, str(board / 'test/output_permission' / test)],
                                            cwd=board, capture_output=True, text=True, check=False)
                    native.write(result.stdout + result.stderr)
                    print(result.stdout, end='')
                    if result.returncode:
                        raise RuntimeError(f'{test} exited {result.returncode}: {result.stderr}')
            record['native_tests_passed'] = True
        environment = {**os.environ, 'PLATFORMIO_SETTING_ENABLE_TELEMETRY': 'no'}
        command = [sys.executable, '-m', 'platformio', 'run', '-e', selected, '-j', '2']
        record['command'] = command
        with (output / 'compiler.txt').open('w') as log:
            process = subprocess.Popen(command, cwd=board, env=environment,
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True)
            for line in process.stdout:
                log.write(line)
                print(line, end='', flush=True)
            code = process.wait()
        record['compiler_exit'] = code
        if code:
            raise RuntimeError(f'compiler exited {code}')
        pkg = subprocess.run([sys.executable, '-m', 'platformio', 'pkg', 'list',
                              '-e', selected], cwd=board, env=environment,
                             capture_output=True, text=True, check=True)
        (output / 'resolved-packages.txt').write_text(pkg.stdout)
        core = Path(environment.get('PLATFORMIO_CORE_DIR', Path.home() / '.platformio'))
        nm = (core / 'packages/toolchain-riscv32-esp/bin/riscv32-esp-elf-nm'
              if args.variant == 'bridge' else
              core / 'packages/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-nm')
        build = board / '.pio/build' / selected
        symbols = subprocess.run([str(nm), '-C', str(build / 'firmware.elf')],
                                 capture_output=True, text=True, check=True).stdout
        (output / 'linked-symbols.txt').write_text(symbols)
        required = (('LoRaClass::begin(',) if args.variant == 'bridge' else
                    ('dshot_out::begin()', 'rmt_write_items') if selected == 'esp32-rmt' else
                    ('thruster_link::send(',))
        if not all(symbol in symbols for symbol in required):
            raise ValueError(f'linked image did not prove the requested implementation: {required}')
        record['linked_backend_symbols_verified'] = list(required)
        record['images'] = {}
        for name in ('firmware.elf', 'firmware.bin', 'firmware.map'):
            image = build / name
            if not image.is_file():
                raise FileNotFoundError(image)
            blob = image.read_bytes()
            record['images'][name] = {'bytes': len(blob),
                                     'sha256': hashlib.sha256(blob).hexdigest()}
        record['build_passed'] = True
        return 0
    except Exception as exc:
        record['error'] = f'{type(exc).__name__}: {exc}'
        print(record['error'], file=sys.stderr)
        return 1
    finally:
        record['elapsed_seconds'] = time.monotonic() - started
        record['finished_utc'] = datetime.now(timezone.utc).isoformat()
        (output / 'result.json').write_text(json.dumps(record, indent=2) + '\n')


if __name__ == '__main__':
    raise SystemExit(main())
