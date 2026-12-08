"""Reset, reboot and the bootloader stay out of the stack; persistence is one tool (#617).

SROT's PREFLIGHT_STORAGE p1=2 resets every parameter AND the learned motor
directions; on this hull that flips FRAME_REVERSE and inverts every axis.
PREFLIGHT_REBOOT_SHUTDOWN and the bootloader take the board away. None of these
is a verb, a mission step or a workaround in a node: a module that sends one
fails here. Saving to flash (p1=1) is allowed in exactly the operator tool that
refuses an armed board, reads every write back and waits for the board's own
"Params saved" line, not the ACK.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from code_text import code_only   # noqa: E402

NEVER = ('PREFLIGHT_REBOOT_SHUTDOWN', 'FLASH_BOOTLOADER', 'REBOOT_SHUTDOWN')
PERSIST = 'PREFLIGHT_STORAGE'
PERSISTS = {'tools/pool/srot_fix_gcs_id.py'}


def _code():
    for path in sorted((ROOT / 'src').rglob('*.py')) + sorted((ROOT / 'tools').rglob('*.py')):
        rel = path.relative_to(ROOT).as_posix()
        if '/test/' in rel or rel.startswith('test/'):
            continue
        yield rel, code_only(path.read_text(errors='ignore'))


def test_no_module_resets_reboots_or_enters_the_bootloader():
    hits = [(rel, w) for rel, code in _code() for w in NEVER if w in code]
    assert not hits, f'maintenance commands sent by the stack: {hits}'


def test_only_the_guarded_tool_persists_to_flash():
    found = {rel for rel, code in _code() if PERSIST in code}
    assert found == PERSISTS, f'PREFLIGHT_STORAGE sent outside the guarded tool: {found}'


def test_the_persisting_tool_keeps_its_guards():
    code = code_only((ROOT / 'tools/pool/srot_fix_gcs_id.py').read_text())
    assert "VEHICLE IS ARMED" in code                    # refuses an armed board
    assert "'param' in low and 'saved' in low" in code   # the board's line, not the ACK
    assert ', 0, 1, 0, 0, 0, 0, 0, 0)' in code.replace('\n', ' ')  # p1 = 1: save, never reset


def test_no_verb_is_a_maintenance_command():
    sys.path.insert(0, str(ROOT / 'src' / 'mongla_control'))
    from mongla_control.commands import COMMANDS
    names = {c if isinstance(c, str) else getattr(c, 'name', str(c)) for c in COMMANDS}
    bad = {n for n in names for w in ('reboot', 'reset_param', 'factory', 'bootloader', 'save_param')
           if w in n}
    assert not bad, bad
