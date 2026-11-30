#!/usr/bin/env python3
"""Compile the named ESP32 RMT backend against the main or paired board tree.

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
    parser.add_argument('variant', choices=('main', 'recovered'))
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    board = output / 'board'
    record = {
        'started_utc': datetime.now(timezone.utc).isoformat(),
        'variant': args.variant, 'backend': 'esp32-rmt',
        'hardware_qualified': False, 'build_passed': False,
        'host_candidate_commit': git(ROOT, 'rev-parse', 'HEAD'),
        'rmt_patch_sha256': hashlib.sha256(RMT_PATCH.read_bytes()).hexdigest(),
    }
    started = time.monotonic()
    try:
        spec = json.loads(MANIFEST.read_text())
        record['board_base_commit'] = spec['base_commit']
        board.mkdir()
        git(board, 'init', '-q')
        git(board, 'fetch', '--depth=1', spec['repository'], spec['base_commit'])
        git(board, 'checkout', '--detach', 'FETCH_HEAD')
        if git(board, 'rev-parse', 'HEAD') != spec['base_commit']:
            raise ValueError('board base mismatch')
        if args.variant == 'recovered':
            record['paired_candidate'] = apply_candidate(board)
        git(board, 'apply', '--check', '--index', str(RMT_PATCH))
        git(board, 'apply', '--index', str(RMT_PATCH))
        record['rmt_source_tree'] = git(board, 'write-tree')
        environment = {**os.environ, 'PLATFORMIO_SETTING_ENABLE_TELEMETRY': 'no'}
        command = [sys.executable, '-m', 'platformio', 'run', '-e', 'esp32-rmt', '-j', '2']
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
                              '-e', 'esp32-rmt'], cwd=board, env=environment,
                             capture_output=True, text=True, check=True)
        (output / 'resolved-packages.txt').write_text(pkg.stdout)
        core = Path(environment.get('PLATFORMIO_CORE_DIR', Path.home() / '.platformio'))
        nm = core / 'packages/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-nm'
        build = board / '.pio/build/esp32-rmt'
        symbols = subprocess.run([str(nm), '-C', str(build / 'firmware.elf')],
                                 capture_output=True, text=True, check=True).stdout
        (output / 'linked-symbols.txt').write_text(symbols)
        if 'dshot_out::begin()' not in symbols or 'rmt_write_items' not in symbols:
            raise ValueError('linked image did not prove the requested RMT implementation')
        record['linked_rmt_symbols_verified'] = True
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
