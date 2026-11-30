#!/usr/bin/env python3
"""Verify and apply the exact paired firmware proposal in an isolated CI checkout.

Upstream main is behaviour14 and this host requires15. The patch is a proposal,
not an upstream commit or a deployment. Fail closed on any base, patch or tree
mismatch; never fall back to compiling the incompatible upstream tree.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys

MANIFEST = Path(__file__).resolve().parents[1] / 'bench/control_bench/FIRMWARE_CANDIDATE.json'


def git(firmware: Path, *args: str) -> str:
    return subprocess.run(['git', '-C', str(firmware), *args], check=True,
                          capture_output=True, text=True).stdout.strip()


def apply_candidate(firmware: Path, manifest: Path = MANIFEST) -> dict:
    spec = json.loads(manifest.read_text())
    patch = manifest.parent / spec['patch']
    if hashlib.sha256(patch.read_bytes()).hexdigest() != spec['patch_sha256']:
        raise ValueError('candidate patch SHA256 mismatch; nothing applied')
    if git(firmware, 'rev-parse', 'HEAD') != spec['base_commit']:
        raise ValueError('firmware base commit mismatch; nothing applied')
    if git(firmware, 'status', '--porcelain'):
        raise ValueError('candidate requires an isolated clean checkout; nothing applied')
    git(firmware, 'apply', '--check', '--index', str(patch.resolve()))
    git(firmware, 'apply', '--index', str(patch.resolve()))
    tree = git(firmware, 'write-tree')
    if tree != spec['result_tree']:
        raise ValueError(f'candidate tree mismatch: {tree}; refusing to build')
    return {**spec, 'verified_tree': tree,
            'validation_scope': 'proposed host/firmware pair; no board deployment'}


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit('usage: apply_firmware_candidate.py <isolated-firmware-checkout>')
    print(json.dumps(apply_candidate(Path(sys.argv[1])), indent=2))


if __name__ == '__main__':
    main()
