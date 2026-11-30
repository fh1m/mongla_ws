#!/usr/bin/env python3
"""Build the pinned Bondor candidate and launch its real desktop app under Xvfb.

Run on an isolated Linux worker with Node >=20, npm, Xvfb and Electron's shared
libraries installed. No firmware upload, vehicle connection or arming occurs.
Only evidence/ is an artifact: source/dependencies and the fresh desktop profile
remain outside it. Every failed command is retained and fails the job.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
REPOSITORY = 'https://github.com/Compasless/srot-ground-station.git'
BASE = '444f29a87c4eaaa9370c56784e842e355421de2a'
PATCH = ROOT / 'tools/bench/control_bench/bondor-integration.patch'
SMOKE = Path(__file__).with_name('bondor_electron_smoke.cjs')


def stamp() -> str:
    return datetime.now(timezone.utc).isoformat()


def digest(path: Path) -> dict:
    data = path.read_bytes()
    return {'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest()}


def inventory(folder: Path) -> dict:
    return {str(p.relative_to(folder)): digest(p)
            for p in sorted(folder.rglob('*')) if p.is_file()}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    evidence = output / 'evidence'
    evidence.mkdir(parents=True, exist_ok=True)
    source = output / 'source'
    app_dir = source / 'bondor'
    record = {
        'started_utc': stamp(), 'status': 'running', 'repository': REPOSITORY,
        'base_commit': BASE, 'hardware_qualified': False,
        'build_passed': False, 'node_tests_passed': False,
        'electron_node_tests_passed': False, 'native_binding_passed': False,
        'gui_passed': False, 'commands': [],
        'ci_commit': os.environ.get('GITHUB_SHA'),
        'ci_ref': os.environ.get('GITHUB_REF'),
        'qualification_scope': 'Built Electron app, native preload/IPC and disconnected UI; no vehicle I/O',
        'ci_browser_flags': ['--no-sandbox', '--disable-gpu'],
        'limits': ['CI uses Xvfb, software rendering and --no-sandbox; production sandbox/GPU behavior is not qualified',
                   'No installed hardware, physical serial/radio or connected-vehicle UI is qualified'],
    }
    started = time.monotonic()

    def save() -> None:
        (evidence / 'result.json').write_text(json.dumps(record, indent=2) + '\n')

    def run(name: str, command: list[str], *, cwd: Path = ROOT,
            timeout: int = 300, extra_env: dict | None = None) -> str:
        log = evidence / f'{name}.txt'
        entry = {'name': name, 'command': command, 'started_utc': stamp(),
                 'cwd': str(cwd), 'log': log.name, 'timeout_seconds': timeout}
        record['commands'].append(entry)
        save()
        print(f'[{name}] {shlex.join(command)}', flush=True)
        environment = {**os.environ, 'GIT_TERMINAL_PROMPT': '0'}
        # The application must load its production files, never a supplied dev URL.
        environment.pop('ELECTRON_RENDERER_URL', None)
        environment.pop('ELECTRON_RUN_AS_NODE', None)
        environment.update(extra_env or {})
        begin = time.monotonic()
        with log.open('w') as stream:
            process = subprocess.Popen(command, cwd=cwd, env=environment,
                                       stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            try:
                code = process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                entry['timed_out'] = True
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                code = process.returncode
        entry['exit_code'] = code
        entry['elapsed_seconds'] = time.monotonic() - begin
        save()
        text = log.read_text(errors='replace')
        if code or entry.get('timed_out'):
            print(text[-6000:], file=sys.stderr)
            raise RuntimeError(f'{name} failed (exit {code}, timeout={entry.get("timed_out", False)})')
        print(f'[{name}] passed in {entry["elapsed_seconds"]:.2f}s', flush=True)
        return text

    save()
    try:
        if source.exists():
            raise FileExistsError(f'refusing to reuse or delete an existing source checkout: {source}')
        for executable in ('git', 'node', 'npm', 'xvfb-run', 'Xvfb', 'xauth'):
            if shutil.which(executable) is None:
                raise FileNotFoundError(f'required worker executable: {executable}')
        record['patch'] = {'path': str(PATCH.relative_to(ROOT)), **digest(PATCH)}
        record['smoke_harness'] = {'path': str(SMOKE.relative_to(ROOT)), **digest(SMOKE)}
        record['host_candidate_commit'] = run('host-commit', ['git', 'rev-parse', 'HEAD']).strip()
        node = run('node-version', ['node', '--version']).strip()
        if int(node.removeprefix('v').split('.')[0]) < 20:
            raise RuntimeError(f'Node >=20 is required by the behavioral tests; worker has {node}')
        record['node_version'] = node
        record['npm_version'] = run('npm-version', ['npm', '--version']).strip()
        record['python_version'] = sys.version
        run('worker-kernel', ['uname', '-a'])

        source.mkdir()
        run('git-init', ['git', 'init', '-q'], cwd=source)
        run('git-fetch', ['git', 'fetch', '--depth=1', REPOSITORY, BASE], cwd=source)
        run('git-checkout', ['git', 'checkout', '--detach', 'FETCH_HEAD'], cwd=source)
        if run('source-commit', ['git', 'rev-parse', 'HEAD'], cwd=source).strip() != BASE:
            raise ValueError('canonical source commit mismatch')
        run('patch-check', ['git', 'apply', '--check', '--index', str(PATCH)], cwd=source)
        run('patch-apply', ['git', 'apply', '--index', str(PATCH)], cwd=source)
        record['candidate_source_tree'] = run('source-tree', ['git', 'write-tree'], cwd=source).strip()
        # Snapshot authored input before npm creates node_modules and output files.
        (evidence / 'source-hashes.json').write_text(json.dumps(inventory(app_dir), indent=2) + '\n')
        run('npm-ci', ['npm', 'ci', '--no-audit', '--no-fund'], cwd=app_dir, timeout=600)
        run('typecheck', ['npm', 'run', 'typecheck'], cwd=app_dir)
        run('production-build', ['npm', 'run', 'build'], cwd=app_dir)
        record['build_passed'] = True
        (evidence / 'bundle-hashes.json').write_text(json.dumps(inventory(app_dir / 'out'), indent=2) + '\n')
        run('node-tests', ['npm', 'test'], cwd=app_dir)
        record['node_tests_passed'] = True

        electron = app_dir / 'node_modules/electron/dist/electron'
        if not electron.is_file():
            raise FileNotFoundError('npm ci did not install the Electron executable')
        # Loading serialport must load an actual native addon under Electron's ABI.
        # Enumeration is read-only; no serial port is opened or written.
        native_probe = r'''
const fs = require('node:fs'), crypto = require('node:crypto');
const { SerialPort } = require('serialport');
const native = Object.keys(require.cache).filter(p => p.endsWith('.node'));
if (!native.some(p => p.includes('bindings-cpp'))) throw new Error('serialport native addon was not loaded');
SerialPort.list().then(ports => {
  const result = { versions: process.versions, enumerated_ports: ports.length, opened_ports: 0,
    native_modules: native.map(path => ({ path, sha256: crypto.createHash('sha256').update(fs.readFileSync(path)).digest('hex') })) };
  fs.writeFileSync(process.env.BONDOR_NATIVE_RESULT, JSON.stringify(result, null, 2) + '\n');
  console.log(JSON.stringify(result));
}).catch(error => { console.error(error); process.exitCode = 1; });
'''
        run('native-binding', [str(electron), '-e', native_probe], cwd=app_dir, timeout=60,
            extra_env={'ELECTRON_RUN_AS_NODE': '1',
                       'BONDOR_NATIVE_RESULT': str(evidence / 'native-binding.json')})
        record['native_binding_passed'] = True
        tests = [str(p.relative_to(app_dir)) for p in sorted((app_dir / 'tests').glob('*.test.cjs'))]
        if not tests:
            raise ValueError('candidate contains no behavioral tests')
        run('electron-node-tests', [str(electron), '--test', *tests], cwd=app_dir,
            extra_env={'ELECTRON_RUN_AS_NODE': '1'})
        record['electron_node_tests_passed'] = True
        run('source-unchanged', ['git', 'diff', '--exit-code'], cwd=source)
        run('electron-desktop', [
            'xvfb-run', '--auto-servernum', '-e', str(evidence / 'xvfb.txt'),
            '--server-args=-screen 0 1440x1000x24 -nolisten tcp',
            str(electron), *record['ci_browser_flags'], str(SMOKE),
        ], cwd=app_dir, timeout=90, extra_env={
            'BONDOR_SMOKE_APP': str(app_dir),
            'BONDOR_SMOKE_EVIDENCE': str(evidence),
            'BONDOR_SMOKE_PROFILE': str(output / 'desktop-profile'),
        })
        desktop = json.loads((evidence / 'electron-smoke.json').read_text())
        if desktop.get('status') != 'passed' or len(desktop.get('screenshots', [])) != 3:
            raise ValueError('desktop process did not produce a complete passing smoke record')
        for screenshot in desktop['screenshots']:
            if (evidence / screenshot['file']).read_bytes()[:8] != b'\x89PNG\r\n\x1a\n':
                raise ValueError('desktop screenshot is missing or not a PNG')
        record['gui_passed'] = True
        record['status'] = 'passed'
        return 0
    except Exception as exc:
        record['status'] = 'failed'
        record['error'] = f'{type(exc).__name__}: {exc}'
        print(record['error'], file=sys.stderr)
        return 1
    finally:
        record['finished_utc'] = stamp()
        record['elapsed_seconds'] = time.monotonic() - started
        save()
        # Includes failure logs and captures, but never dependencies or the profile.
        hashes = {p.name: digest(p) for p in sorted(evidence.iterdir())
                  if p.is_file() and p.name != 'artifact-hashes.json'}
        (evidence / 'artifact-hashes.json').write_text(json.dumps(hashes, indent=2) + '\n')


if __name__ == '__main__':
    raise SystemExit(main())
