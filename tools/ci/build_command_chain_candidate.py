#!/usr/bin/env python3
"""Reconstruct and test one exact board or bridge proposal without writing upstream.

The manifest pins the public source commit, source tree, patch bytes and result
tree. Nothing runs from the candidate until all four agree. The optional local
source is a read-only object mirror for offline checks, never a working tree to
patch. Target compilation is performed by command-chain.yml after this gate.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
MANIFEST = ROOT / 'tools/bench/control_bench/command_chain/manifest.json'


def git(checkout: Path, *args: str) -> str:
    return subprocess.run(['git', '-C', str(checkout), *args], check=True,
                          capture_output=True, text=True).stdout.strip()


def read_candidate(manifest: Path, name: str) -> tuple[dict, Path]:
    data = json.loads(manifest.read_text())
    if data['schema_version'] != 1:
        raise ValueError('unknown command-chain manifest version')
    spec = data['candidates'][name]
    patch = manifest.parent / spec['patch']
    if patch.resolve().parent != manifest.parent.resolve():
        raise ValueError('candidate patch must be beside its manifest')
    if hashlib.sha256(patch.read_bytes()).hexdigest() != spec['patch_sha256']:
        raise ValueError('candidate patch SHA256 mismatch; nothing applied')
    for field in ('base_commit', 'base_tree', 'result_tree'):
        value = spec[field]
        if len(value) != 40 or any(c not in '0123456789abcdef' for c in value):
            raise ValueError(f'{field} must be an exact Git object ID')
    return spec, patch.resolve()


def checkout_source(destination: Path, spec: dict, source: Path | None) -> None:
    if destination.exists():
        raise ValueError('destination already exists; use a new isolated checkout')
    destination.parent.mkdir(parents=True, exist_ok=True)
    if source is not None:
        # --no-local copies objects through Git rather than sharing writable
        # object files with the caller's mirror. The mirror is never checked out.
        subprocess.run(['git', 'clone', '--no-checkout', '--no-local',
                        str(source.resolve()), str(destination)], check=True)
    else:
        destination.mkdir()
        git(destination, 'init', '-q')
        git(destination, 'remote', 'add', 'origin', spec['repository'])
        git(destination, 'fetch', '--no-tags', '--depth=1', 'origin', spec['base_commit'])
    git(destination, 'checkout', '--detach', spec['base_commit'])


def apply_candidate(checkout: Path, spec: dict, patch: Path) -> dict:
    # Recheck bytes at the application boundary, including direct callers.
    digest = hashlib.sha256(patch.read_bytes()).hexdigest()
    if digest != spec['patch_sha256']:
        raise ValueError('candidate patch SHA256 mismatch; nothing applied')
    base = git(checkout, 'rev-parse', 'HEAD')
    if base != spec['base_commit']:
        raise ValueError('candidate source commit mismatch; nothing applied')
    base_tree = git(checkout, 'rev-parse', 'HEAD^{tree}')
    if base_tree != spec['base_tree']:
        raise ValueError('candidate source tree mismatch; nothing applied')
    if git(checkout, 'status', '--porcelain'):
        raise ValueError('candidate requires a clean checkout; nothing applied')
    git(checkout, 'apply', '--check', '--index', str(patch))
    git(checkout, 'apply', '--index', str(patch))
    result_tree = git(checkout, 'write-tree')
    if result_tree != spec['result_tree']:
        raise ValueError(f'candidate result tree mismatch: {result_tree}; refusing to run')
    return {'source_commit': base, 'source_tree': base_tree,
            'patch_sha256': digest, 'verified_tree': result_tree}


def build_candidate(args: argparse.Namespace) -> dict:
    evidence = args.evidence.resolve()
    locations = [args.destination.resolve(), evidence]
    if args.source is not None:
        locations.append(args.source.resolve())
    # Even refusal must not write evidence into an unrelated checkout or the
    # read-only source mirror. Resolve aliases before creating any directory.
    for index, left in enumerate(locations):
        for right in locations[index + 1:]:
            if left == right or left in right.parents or right in left.parents:
                raise ValueError('destination, evidence and source must be disjoint directories')
    evidence.mkdir(parents=True, exist_ok=True)
    record = {'candidate': args.candidate, 'status': 'refused',
              'scope': 'native source checks; no board deployment or physical timing'}
    try:
        spec, patch = read_candidate(args.manifest.resolve(), args.candidate)
        record['manifest'] = spec
        checkout_source(args.destination.resolve(), spec, args.source)
        record.update(apply_candidate(args.destination.resolve(), spec, patch))
        # A failed identity check above must never reach an executable from the
        # candidate. This runner compiles actual native sources in its own temp dir.
        test = args.destination.resolve() / spec['native_test']
        if not test.resolve().is_relative_to(args.destination.resolve()):
            raise ValueError('native test must be inside the verified checkout')
        command = [sys.executable, str(test)]
        record['native_command'] = command
        with (evidence / 'native-regressions.log').open('w') as log:
            result = subprocess.run(command, cwd=args.destination, stdout=log,
                                    stderr=subprocess.STDOUT, check=False)
        record['native_returncode'] = result.returncode
        print((evidence / 'native-regressions.log').read_text(), end='')
        if result.returncode:
            raise ValueError(f'native regression failed with exit {result.returncode}')
        record['status'] = 'native-passed'
        return record
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as exc:
        record['error'] = str(exc)
        if isinstance(exc, subprocess.CalledProcessError):
            record['command_stdout'] = exc.stdout
            record['command_stderr'] = exc.stderr
        raise
    finally:
        (evidence / 'candidate.json').write_text(json.dumps(record, indent=2) + '\n')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', choices=('board', 'bridge'))
    parser.add_argument('--destination', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, default=MANIFEST)
    parser.add_argument('--source', type=Path,
                        help='read-only local object mirror instead of fetching public GitHub')
    args = parser.parse_args()
    try:
        print(json.dumps(build_candidate(args), indent=2))
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
