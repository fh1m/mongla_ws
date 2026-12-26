"""Drift guard: our pinned SROT wire constants vs the firmware's own headers.

The SROT protocol is hand-mirrored in FOUR places -- the firmware (`include/config.h`,
`src/comms/mav_commands.cpp`), the LoRa struct (`shared/lora_telem_proto.h`), Bondor's
`bondor/src/shared/protocol.ts`, and this workspace's `fc/srot_protocol.py`. Keeping
them in sync by hand is a deliberate choice (three separate repos, three languages);
what is NOT acceptable is drift going unnoticed.

The failure mode is why this file exists: a mismatched constant raises nothing. A wrong
move-type code sends a valid command that does the wrong thing; a wrong mode int gets
DENIED with no clue why; a wrong `PCA_RELAY_BASE_CH` fires the wrong payload channel.
There is no exception to catch -- only a vehicle behaving oddly in the water.

Skips cleanly when the sibling repo is not checked out (CI, a fresh clone, the Pi),
so this can never block a build. It is a canary, not a dependency.
"""

import re
from pathlib import Path

import pytest

from arati_control.fc import srot_protocol as sp

# The firmware repo lives under Arati_others/, a sibling of Ros_workspaces/.
# Walk up rather than counting parents, so this survives the workspace being
# moved or nested differently on the Pi. SROT_FW_DIR overrides.
def _find_firmware() -> Path | None:
    import os
    override = os.environ.get('SROT_FW_DIR')
    if override:
        return Path(override)
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'Arati_others' / 'srot-control-board'
        if (candidate / 'include' / 'config.h').is_file():
            return candidate
    # Walking up from __file__ finds nothing when the tests run from a git
    # WORKTREE (/tmp/.../srot_wt) or from the vehicle's own checkout, because
    # Arati_others is not above either path. The whole suite then SKIPS -- 24
    # silent passes-that-are-not-passes, in the two places the answer matters
    # most. So also walk up from the real repository, which a worktree still
    # points at.
    try:
        import subprocess
        common = subprocess.run(
            ['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'],
            cwd=Path(__file__).resolve().parent, capture_output=True, text=True,
            timeout=5)
        if common.returncode == 0:
            for parent in Path(common.stdout.strip()).resolve().parents:
                candidate = parent / 'Arati_others' / 'srot-control-board'
                if (candidate / 'include' / 'config.h').is_file():
                    return candidate
    except Exception:
        pass
    return None


_FW = _find_firmware()

pytestmark = pytest.mark.skipif(
    _FW is None,
    reason='SROT firmware repo not checked out beside this workspace')


def _read(*parts) -> str:
    return (_FW.joinpath(*parts)).read_text(errors='ignore')


def _define(text: str, name: str):
    """Value of a `#define NAME <int>` (ignores trailing comments/casts)."""
    m = re.search(rf'^\s*#define\s+{re.escape(name)}\s+\(?(\d+)', text, re.M)
    return int(m.group(1)) if m else None


# The firmware env Kutum flashes onto the vehicle, newest name first.
VEHICLE_ENVS = ('esp32-icm-arati', 'esp32-icm-torpedo7')  # the second is its name before srot #172


def _vehicle_baud():
    """The MAVLink baud of the vehicle build: MAVLINK_BAUD_FAST when its env
    sets SROT_USB_1MBAUD, else MAVLINK_BAUD (include/config.h selects the same)."""
    from configparser import ConfigParser
    pio = ConfigParser(interpolation=None)
    pio.read_string(_read('platformio.ini'))
    env = next((f'env:{e}' for e in VEHICLE_ENVS if pio.has_section(f'env:{e}')), None)
    cfg = _read('include', 'config.h')
    if env is None:                       # firmware from before the vehicle env
        return 'env:esp32doit-devkit-v1', _define(cfg, 'MAVLINK_BAUD')
    fast = 'SROT_USB_1MBAUD' in pio.get(env, 'build_flags', fallback='')
    return env, _define(cfg, 'MAVLINK_BAUD_FAST' if fast else 'MAVLINK_BAUD')


def test_srot_move_command_id():
    """31000 is the one custom verb; everything the vehicle does routes through it."""
    src = _read('src', 'comms', 'mav_commands.cpp')
    assert re.search(r'MAV_CMD_SROT_MOVE\s*=?\s*31000|case\s+31000', src) or \
        '31000' in src, 'MAV_CMD_SROT_MOVE 31000 not found in the firmware dispatch'
    assert sp.CMD_SROT_MOVE == 31000


def test_the_battery_compensation_name_matches_the_firmware():
    from arati_control.fc.srot_fc import SrotFC
    stream = _read('src', 'comms', 'mav_stream.cpp')
    if '"BAT_COMP"' not in stream:
        pytest.skip('This firmware does not report its battery compensation (srot #143)')
    assert f'"{SrotFC.BATTERY_COMP_NAME}"' in stream


def test_move_request_envelope_matches_the_firmware():
    from arati_control.fc import srot_moves
    cfg = _read('include', 'config.h')
    if _define(cfg, 'SROT_MOVE_MAX_DURATION_S') is None:
        pytest.skip('This firmware predates MOVE admission bounds (srot #138)')
    for name, ours in (
        ('SROT_MOVE_MAX_DURATION_S', srot_moves.MAX_DURATION_S),
        ('SROT_MOVE_MAX_DEPTH_M', srot_moves.MAX_DEPTH_M),
        ('SROT_MOVE_MAX_TURN_DEG', srot_moves.MAX_TURN_DEG),
        ('SROT_MOVE_MAX_YAW_RATE_DPS', srot_moves.MAX_YAW_RATE_DPS),
        ('SROT_MOVE_MAX_STYLE_COUNT', srot_moves.MAX_STYLE_COUNT),
    ):
        assert _define(cfg, name) == ours, name


def test_the_docs_say_what_the_board_does_after_a_move():
    """A finished move hands back to DEPTH_HOLD; our docs said AUTO never exits
    for five days after the firmware stopped doing that."""
    loop = _read('src', 'tasks', 'task_control_loop.cpp')
    # Rev 23 hands back to POS_HOLD when the move started there, else as before.
    # Comments are removed first, so the pattern needs no repeated comment group
    # (that one backtracks exponentially: CodeQL py/redos).
    loop = re.sub(r'//[^\n]*', '', loop)
    hands_back = re.search(
        r'if \(handoff\)\s*\{\s*control\.mode = (?:'
        r'in\.depth_ok \? FlightMode::DEPTH_HOLD : FlightMode::STABILIZE;|'
        r'!in\.depth_ok \? FlightMode::STABILIZE\s*: control\.mv_return_pos_hold '
        r'\? FlightMode::POS_HOLD\s*: FlightMode::DEPTH_HOLD;)', loop)
    not_cancelled = 'outcome != MoveOutcome::CANCELLED' in loop
    root = Path(__file__).resolve().parents[3]
    for doc in ('CLAUDE.md', '.claude/context/missions/mission-cookbook.md', 'README.md'):
        text = (root / doc).read_text()
        says_never = re.search(r'AUTO`? never exit', text) is not None
        if hands_back and not_cancelled:
            assert not says_never, f'{doc} says AUTO never exits; the board hands back'
        else:
            assert says_never or 'leaves `AUTO`' not in text, (
                f'{doc} says a finished move leaves AUTO; this firmware does not')


def test_move_failure_details_match_the_firmware():
    cfg = _read('include', 'config.h')
    timeout = _define(cfg, 'SROT_MOVE_DETAIL_TIMED_OUT')
    not_started = _define(cfg, 'SROT_MOVE_DETAIL_NOT_STARTED')
    if timeout is None and not_started is None:
        pytest.skip('This firmware predates move failure details')
    assert timeout == sp.MOVE_DETAIL_TIMED_OUT
    assert not_started == sp.MOVE_DETAIL_NOT_STARTED
    assert _define(cfg, 'SROT_MOVE_DETAIL_REACHED') == sp.MOVE_DETAIL_REACHED


def test_move_request_token_layout_matches_the_firmware():
    """The token and the detail share result_param2; a different shift or mask
    reads another request's token, or a token as a failure reason."""
    cfg = _read('include', 'config.h')
    shift = _define(cfg, 'SROT_MOVE_TOKEN_SHIFT')
    if shift is None:
        # Firmware before srot-control-board#119 ignores param6. The row says so.
        assert sp.BOARD_SUPPORT['move_request_token'][0] == 'experimental'
        pytest.skip('This firmware predates the SROT_MOVE request token')
    assert shift == sp.MOVE_TOKEN_SHIFT
    hexdef = lambda name: int(re.search(  # noqa: E731
        rf'^\s*#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)', cfg, re.M).group(1), 0)
    assert hexdef('SROT_MOVE_DETAIL_MASK') == sp.MOVE_DETAIL_MASK
    assert hexdef('SROT_MOVE_TOKEN_MAX') == sp.MOVE_TOKEN_MAX
    assert hexdef('SROT_MOVE_CAP_TOKEN') == sp.MOVE_CAP_TOKEN
    # The largest token with the largest detail is still a positive int32.
    assert (sp.MOVE_TOKEN_MAX << sp.MOVE_TOKEN_SHIFT | sp.MOVE_DETAIL_MASK) < 2 ** 31
    # The token rides param6 and the capability is named MOVE_CAP.
    assert re.search(r'srotMoveToken\(\s*p\[5\]\s*\)', _read('src', 'comms', 'mav_commands.cpp'))
    assert '"MOVE_CAP"' in _read('src', 'comms', 'mav_stream.cpp')
    assert sp.BOARD_SUPPORT['move_request_token'][0] == 'stock', (
        'the firmware beside this workspace returns request tokens: '
        'mark the BOARD_SUPPORT row stock')


def test_move_type_codes_match_the_firmware_enum():
    """p1 is a 0-based WIRE code; the firmware stores movement::Type = p1 + 1.

    If that +1 offset ever changes, every single motion verb silently becomes a
    different manoeuvre -- `forward` would strafe. This is the highest-consequence
    constant in the whole protocol.
    """
    hdr = _read('src', 'control', 'movement.h')
    m = re.search(r'enum\s+class\s+Type\s*[^{]*\{([^}]*)\}', hdr, re.S)
    assert m, 'movement::Type enum not found'
    names = [n.strip().split('=')[0].strip()
             for n in m.group(1).split(',') if n.strip()]
    # NONE=0, then FWD, BACK, LEFT, RIGHT, TURN, DIVE, STOP, HOLD, STYLE, ARC
    assert names[0] == 'NONE', f'movement::Type no longer starts at NONE: {names}'
    order = names[1:]
    ours = [
        (sp.MOVE_FORWARD,  'FWD'),   (sp.MOVE_BACK,     'BACK'),
        (sp.MOVE_STRAFE_L, 'LEFT'),  (sp.MOVE_STRAFE_R, 'RIGHT'),
        (sp.MOVE_TURN,     'TURN'),  (sp.MOVE_DIVE,     'DIVE'),
        (sp.MOVE_STOP,     'STOP'),  (sp.MOVE_HOLD,     'HOLD'),
        (sp.MOVE_STYLE,    'STYLE'), (sp.MOVE_ARC,      'ARC'),
        (sp.MOVE_DIST,     'DIST'),
    ]
    for wire_code, fw_name in ours:
        assert order[wire_code] == fw_name, (
            f'wire p1={wire_code} maps to movement::Type {order[wire_code]}, '
            f'but srot_protocol calls it {fw_name}')


def test_flight_mode_ints_match():
    """A wrong mode int is a silent DENIED, or worse, the WRONG mode engaged."""
    hdr = _read('include', 'state_types.h')
    m = re.search(r'enum\s+class\s+FlightMode\s*[^{]*\{([^}]*)\}', hdr, re.S)
    assert m, 'FlightMode enum not found'
    # Scan name=value pairs directly: the entries carry // comments (which contain
    # commas), so splitting on ',' loses everything after the first one.
    fw = {name: int(value)
          for name, value in re.findall(r'(\w+)\s*=\s*(\d+)', m.group(1))}
    for name, value in (('STABILIZE', sp.MODE_STABILIZE), ('ACRO', sp.MODE_ACRO),
                        ('DEPTH_HOLD', sp.MODE_DEPTH_HOLD), ('SURFACE', sp.MODE_SURFACE),
                        ('POS_HOLD', sp.MODE_POS_HOLD),
                        ('MANUAL', sp.MODE_MANUAL), ('AUTO', sp.MODE_AUTO)):
        assert fw.get(name) == value, (
            f'FlightMode::{name} is {fw.get(name)} on the board, {value} here')


def test_every_firmware_flight_mode_has_a_name():
    """The other direction: we must not be MISSING a mode the board can report.

    The check above compares the modes we already declare -- so it stays green when
    the firmware ADDS one, which is exactly how STUNT (100) and PATTERN (101) sat
    unmapped. An unmapped custom_mode surfaces on /arati/state as 'UNKNOWN(100)',
    which reads like a comms fault rather than a real mode the hull is flying.

    Asserting on the firmware enum as a SET, not on the entries we happened to
    write down, is what makes this catch an addition instead of only a change.
    """
    hdr = _read('include', 'state_types.h')
    m = re.search(r'enum\s+class\s+FlightMode\s*[^{]*\{([^}]*)\}', hdr, re.S)
    assert m, 'FlightMode enum not found'
    fw = {name: int(value)
          for name, value in re.findall(r'(\w+)\s*=\s*(\d+)', m.group(1))}
    missing = {name: value for name, value in fw.items()
               if value not in sp.MODE_NAMES}
    assert not missing, (
        f'firmware FlightMode values with no MODE_NAMES entry: {missing}. '
        f'Add them to srot_protocol.MODE_NAMES -- and to MODE_NOT_SETTABLE too if '
        f'DO_SET_MODE cannot select them.')


def test_movement_phase_codes_match_the_firmware_enum():
    """MV_STATE: 6 is HOLD and 7 is DONE, not 6 = done.

    Both this repo and JETSON_COMMS.md stopped at `6: done` for a while, so a
    station-keeping HOLD leg was reported as finished while the vehicle was still
    holding. Harmless for completion (the terminal ACK is the authority) which is
    precisely why it survived unnoticed -- it only ever showed up in a log line.
    """
    src = _read('src', 'control', 'movement.cpp')
    m = re.search(r'enum\s*\{\s*(PH_IDLE[^}]*)\}', src)
    assert m, 'movement phase enum not found in movement.cpp'
    # `enum { PH_IDLE = 0, PH_CRUISE, PH_BRAKE, ... }` -- implicit increment after
    # the first, so position IS the value.
    names = [p.strip().split('=')[0].strip() for p in m.group(1).split(',') if p.strip()]
    # Guard the PARSE before trusting it. Position-as-value only holds while the
    # firmware assigns PH_IDLE = 0 and lets the rest increment implicitly; an
    # explicit value or a gap would shift everything silently. And a regex that
    # matched only the first two entries would sail through the loop below having
    # checked almost nothing -- which is the same "green test, changed behaviour"
    # failure this whole file exists to prevent.
    assert len(names) == 10, f'expected 10 movement phases, parsed {len(names)}: {names}'
    assert '=' not in m.group(1).split(',', 1)[1], (
        'a later phase now carries an explicit value -- position is no longer the '
        'value, so this test must parse name=value pairs instead')
    expected = {
        'PH_IDLE': sp.MV_IDLE,   'PH_CRUISE': sp.MV_CRUISE, 'PH_BRAKE': sp.MV_BRAKE,
        'PH_TURN': sp.MV_TURN,   'PH_DIVE': sp.MV_DIVE,     'PH_STYLE': sp.MV_STYLE,
        'PH_HOLD': sp.MV_HOLD,   'PH_DONE': sp.MV_DONE,
        'PH_TARGET': sp.MV_TARGET, 'PH_PATH': sp.MV_PATH,
    }
    for index, fw_name in enumerate(names):
        assert expected.get(fw_name) == index, (
            f'firmware {fw_name} == {index}, srot_protocol has {expected.get(fw_name)}')


def test_payload_and_link_constants_match():
    cfg = _read('include', 'config.h')
    # Relay instance n -> PCA channel PCA_RELAY_BASE_CH + n. Off by one = wrong payload.
    assert _define(cfg, 'PCA_RELAY_BASE_CH') == sp.PCA_RELAY_BASE_CH
    assert _define(cfg, 'PCA9685_NUM_CH') == sp.PCA9685_NUM_CH
    # Baud: a mismatch here is a link that never opens (loud, but cheap to catch).
    assert _vehicle_baud()[1] == sp.BAUD
    # GCS failsafe window -- the board surfaces after this much heartbeat silence.
    assert _define(cfg, 'GCS_FAILSAFE_MS') == sp.GCS_FAILSAFE_MS


def test_vehicle_ids_match():
    cfg = _read('include', 'config.h')
    assert _define(cfg, 'MAV_SYSTEM_ID') == sp.VEHICLE_SYSID
    assert _define(cfg, 'MAV_COMPONENT_ID') in (None, sp.VEHICLE_COMPID)


def test_firmware_behaviour_rev_is_new_enough():
    """The board must be at or above the behaviour revision this host assumes.

    Replaces `test_stop_still_does_not_apply_reverse_thrust`, which asserted on the
    SHAPE of the firmware's C++ -- it grepped the `Type::STOP` case for `abort()`
    to decide whether MOVE_STOP still coasted.

    That failed silently in the way that matters. The firmware fixed MOVE_STOP by
    restoring the outgoing leg's axis and speed (which `start()` had zeroed before
    the switch), so the string never appeared, the test stayed GREEN, and the
    behaviour changed underneath it. Had we trusted it we would have kept
    `_brake_last_leg` and braked the hull twice. Their own suggested fix -- routing
    STOP through `abort()` -- would not have worked either, for the same reason:
    `abort()` does not restore those fields.

    Source text is a brittle proxy for behaviour. `SROT_FW_BEHAVIOUR_REV` is a
    number the board bumps deliberately, with each revision's meaning documented
    beside it in `include/config.h`.
    """
    src = _read('include', 'config.h')
    m = re.search(r'#define\s+SROT_FW_BEHAVIOUR_REV\s+(\d+)', src)
    assert m, (
        'SROT_FW_BEHAVIOUR_REV not found in include/config.h -- firmware predates '
        'the behaviour-revision signal (added 2026-08-01). Anything older than '
        'rev 2 COASTS on MOVE_STOP and we no longer carry a host brake.')
    rev = int(m.group(1))
    assert rev >= sp.FW_BEHAVIOUR_REV_REQUIRED, (
        f'firmware behaviour rev {rev} < required {sp.FW_BEHAVIOUR_REV_REQUIRED}. '
        f'Rev 1 coasts on MOVE_STOP and strands a move on IN_PROGRESS when a '
        f'failsafe displaces AUTO. Either flash rev >= '
        f'{sp.FW_BEHAVIOUR_REV_REQUIRED} or restore the host-side workarounds.')


def test_our_known_current_rev_matches_the_firmware():
    """`sp.FW_BEHAVIOUR_REV` must equal the firmware's actual rev, not merely clear
    the required floor.

    The test above only asserts `rev >= FW_BEHAVIOUR_REV_REQUIRED` (2), so our
    "known current" constant was free to rot -- and it did: it sat at 9 while the
    board shipped 10, 11, 12, 13, 14. Nothing failed, because 9 >= 2.

    What that cost, concretely. Rev 10 CORRECTED AN INVERTED YAW SENSE, so every
    heading recorded against <= 9 is negated. Rev 13 made SROT_MOVE require ARMED,
    changing what TEMPORARILY_REJECTED means on the wire. Both are behaviour a
    consumer must branch on, and both were invisible here for five revisions.

    Bumping this constant is not bookkeeping: each revision's meaning is
    written down in .claude/context/platform/firmware-revisions.md, and this
    assertion is what forces someone to read the firmware's ladder and write it.
    """
    src = _read('include', 'config.h')
    m = re.search(r'#define\s+SROT_FW_BEHAVIOUR_REV\s+(\d+)', src)
    assert m, 'SROT_FW_BEHAVIOUR_REV not found in include/config.h'
    rev = int(m.group(1))
    assert rev == sp.FW_BEHAVIOUR_REV, (
        f'firmware is at behaviour rev {rev}, srot_protocol.FW_BEHAVIOUR_REV says '
        f'{sp.FW_BEHAVIOUR_REV}. Read include/config.h\'s revision ladder for '
        f'{sp.FW_BEHAVIOUR_REV + 1}..{rev}, record what each one changes in '
        f'.claude/context/platform/firmware-revisions.md, and branch on anything '
        f'a consumer feels.')


def test_esc_status_291_is_absent_from_our_dialect():
    """Pins the reason /arati/esc_rpm cannot be built on ESC_STATUS today.

    pymavlink discards any msgid missing from its CRC-extra table SILENTLY. Upstream
    removed the WIP messages 290/291 from `common`, so the board's ESC_STATUS never
    reaches `master.messages` -- zero RPM that looks exactly like an ESC/wiring fault.
    Bondor hit this and lost every RPM packet (their connection.ts:40-51).

    If this test starts FAILING, pymavlink gained the message: delete the
    ESC_TELEMETRY fallback in SrotFC.telemetry() and read 291 directly.

    Asserted against the runtime dialect, not against `dialects.v20.ardupilotmega`.
    This test used to import the v20 module directly and check ITS map -- which is a
    different object from the one the vehicle decodes with. pymavlink binds ONE dialect
    at import time from the environment, and the DEFAULT is `dialects.v10.ardupilotmega`
    (MAVLink 1), where 11030/11031 do not exist. So the old assertion passed while a
    default-configured connection decoded nothing: green test, zero RPM.

    Measured on the board in-vehicle: with the default dialect the ESC frames arrive and
    are reported as UNKNOWN_291 / UNKNOWN_11030 / UNKNOWN_11031. Importing `srot_fc`
    (which sets MAVLINK20 before importing pymavlink) is what makes
    the map below the real one. Test what runs.
    """
    from arati_control.fc import srot_fc            # noqa: F401  -- sets MAVLINK20
    from pymavlink import mavutil
    runtime_map = mavutil.mavlink.mavlink_map

    assert mavutil.mavlink.__name__.startswith('pymavlink.dialects.v20'), (
        f'runtime dialect is {mavutil.mavlink.__name__}, not v20 -- MAVLINK20 was not '
        f'set before pymavlink was imported, and the ESC telemetry will silently vanish')
    assert 291 not in runtime_map, (
        'ESC_STATUS (291) is now in the dialect -- simplify SrotFC.telemetry()')
    # The fallback we rely on instead must exist, or there is no RPM path at all.
    assert 11030 in runtime_map and 11031 in runtime_map, \
        'ESC_TELEMETRY_1_TO_4 / 5_TO_8 missing -- no usable RPM message remains'


# --------------------------------------------------------------------------- #
#  MAV_RESULT values -- pinned against the firmware's OWN vendored enum         #
# --------------------------------------------------------------------------- #
# Added 2026-08-03 after `ACK_TEMPORARILY_REJECTED` was found to be 3, which is
# MAV_RESULT_UNSUPPORTED. Nothing caught it because this file pinned command ids
# and channel constants but never the RESULT codes -- and a wrong result code is
# the quietest possible bug: the board answers correctly, we misread the answer.
#
# The two directions it broke, neither visible in a log:
#   * a real mutex miss (wire 1) was not in TERMINAL_ACKS, so the move ACK loop
#     polled to the end of its budget and reported a bogus TIMEOUT + braked; and
#   * a genuine UNSUPPORTED (wire 3) was reported as "board busy, safe to retry",
#     advice that can never come true.

def test_mav_result_values_match_the_firmware_enum():
    """Parse `MAV_RESULT_*=<n>` out of the firmware's vendored common.h."""
    common = _FW / 'lib' / 'mavlink' / 'common' / 'common.h'
    if not common.is_file():
        pytest.skip('vendored common.h not present in the firmware checkout')
    text = common.read_text(errors='ignore')
    fw = {m.group(1): int(m.group(2))
          for m in re.finditer(r'MAV_RESULT_([A-Z_]+)\s*=\s*(\d+)', text)}
    assert fw, 'could not parse any MAV_RESULT_* from common.h'

    ours = {
        'ACCEPTED':             sp.ACK_ACCEPTED,
        'TEMPORARILY_REJECTED': sp.ACK_TEMPORARILY_REJECTED,
        'DENIED':               sp.ACK_DENIED,
        'UNSUPPORTED':          sp.ACK_UNSUPPORTED,
        'FAILED':               sp.ACK_FAILED,
        'IN_PROGRESS':          sp.ACK_IN_PROGRESS,
        'CANCELLED':            sp.ACK_CANCELLED,
    }
    for name, mine in ours.items():
        if name in fw:
            assert mine == fw[name], (
                f'ACK_{name} is {mine} here but MAV_RESULT_{name}={fw[name]} in the '
                f'firmware. A wrong result code misreads a correct answer.')


def test_the_ack_codes_are_distinct():
    """The bug was two names sharing value 3. Their CALLER ADVICE is opposite --
    TEMPORARILY_REJECTED means retry, UNSUPPORTED means never retry -- so a
    collision here is not cosmetic."""
    codes = [sp.ACK_ACCEPTED, sp.ACK_TEMPORARILY_REJECTED, sp.ACK_DENIED,
             sp.ACK_UNSUPPORTED, sp.ACK_FAILED, sp.ACK_IN_PROGRESS,
             sp.ACK_CANCELLED]
    assert len(set(codes)) == len(codes), f'duplicate ACK code: {codes}'


def test_in_progress_is_the_only_non_terminal_ack():
    assert sp.ACK_IN_PROGRESS not in sp.TERMINAL_ACKS
    for code in (sp.ACK_ACCEPTED, sp.ACK_DENIED, sp.ACK_FAILED, sp.ACK_CANCELLED,
                 sp.ACK_TEMPORARILY_REJECTED, sp.ACK_UNSUPPORTED):
        assert code in sp.TERMINAL_ACKS


# --------------------------------------------------------------------------- #
#  The +1 offset ITSELF -- the gap the ordering test above cannot see           #
# --------------------------------------------------------------------------- #

def test_the_wire_to_movement_type_offset_is_still_plus_one():
    """`test_move_type_codes_match_the_firmware_enum` asserts the ENUM ORDERING in
    movement.h. It says nothing about the line that applies the offset.

    So if `c.mv_type = (uint8_t)(wire + 1)` in mav_commands.cpp ever became
    `(uint8_t)wire`, or `wire + 2`, that test stays GREEN and every motion verb
    shifts by one -- `forward` becomes `back`, `stop` becomes `hold`. The enum and
    the offset are two independent facts and only one of them was pinned.
    """
    src = _read('src', 'comms', 'mav_commands.cpp')
    m = re.search(r'mv_type\s*=\s*\(\s*uint8_t\s*\)\s*\(\s*wire\s*\+\s*(\d+)\s*\)', src)
    assert m, ('could not find `mv_type = (uint8_t)(wire + N)` in mav_commands.cpp -- '
               'either it was reformatted (update this regex) or the offset moved '
               '(update srot_protocol AND every MOVE_* consumer)')
    assert int(m.group(1)) == 1, (
        f'the wire->movement::Type offset is now +{m.group(1)}, not +1. Every SROT_MOVE '
        f'verb this host sends is off by {int(m.group(1)) - 1}.')


def _stock_last_wire_type() -> int:
    """The largest SROT_MOVE p1 a stock build admits, from the dispatch itself.

    Two shapes: the bound written into the comparison, and (from
    srot-control-board#110) `integerInRange(p[0], 0, last_wire_type)` with the
    bound chosen by SROT_DISTANCE_CONTROL. The stock branch is the `#else`.
    """
    src = _read('src', 'comms', 'mav_commands.cpp')
    m = re.search(r'wire\s*<\s*0\s*\|\|\s*wire\s*>\s*(\d+)', src)
    if m:
        return int(m.group(1))
    assert re.search(r'integerInRange\(\s*p\[0\]\s*,\s*0\s*,\s*last_wire_type\s*\)', src), \
        'could not find the SROT_MOVE p1 range check in mav_commands.cpp'
    m = re.search(r'last_wire_type\s*=\s*#ifdef\s+SROT_DISTANCE_CONTROL\s+#ifdef\s+SROT_FUSED_DISTANCE\s+(\w+)\s*;'
                  r'\s*#else\s+(\w+)\s*;\s*#endif\s+#else\s+(\w+)\s*;\s*#endif', src)
    assert m, 'last_wire_type is no longer chosen by SROT_DISTANCE_CONTROL and SROT_FUSED_DISTANCE'
    assert m.groups()[:2] == ('SROT_MOVE_PATH_WIRE', 'SROT_MOVE_DIST_WIRE'), m.groups()
    cfg = _read('include', 'config.h')
    assert (_define(cfg, m.group(1)), _define(cfg, m.group(2))) == (sp.MOVE_PATH, sp.MOVE_DIST)
    last = _define(cfg, m.group(3))
    assert last is not None, f'{m.group(3)} is not a #define in config.h'
    return last


def test_the_firmware_still_rejects_p1_outside_our_valid_range():
    """VALID_MOVE_TYPES must match the firmware's dispatch bound, or we either send
    something it DENIEs (annoying) or refuse something it would accept (a verb we
    cannot reach)."""
    last = _stock_last_wire_type()
    assert last == max(sp.VALID_MOVE_TYPES), (
        f'firmware accepts p1 up to {last}, we allow up to {max(sp.VALID_MOVE_TYPES)}')


# --------------------------------------------------------------------------- #
#  Which modes DO_SET_MODE will actually accept                                 #
# --------------------------------------------------------------------------- #

def test_mode_not_settable_matches_the_firmware_switch():
    """`MODE_NAMES` says a mode EXISTS; `MODE_NOT_SETTABLE` says we may not ask for
    it. Only the second is about DO_SET_MODE, and nothing pinned it.

    Both directions are failures: asking for a mode the board refuses is a DENIED
    with no explanation, and refusing one it would accept is a verb we can never
    reach from a mission.
    """
    src = _read('src', 'comms', 'mav_commands.cpp')
    m = re.search(r'isSupportedMode[^{]*\{(.*?)\n\}', src, re.S)
    assert m, 'isSupportedMode() not found in mav_commands.cpp'
    accepted = set(re.findall(r'case\s+\(?uint8_t\)?\s*\)?\s*FlightMode::(\w+)', m.group(1)))
    if not accepted:                       # tolerate a different case-label spelling
        accepted = set(re.findall(r'FlightMode::(\w+)', m.group(1)))
    assert accepted, 'parsed no mode labels out of isSupportedMode()'

    name_to_int = {v: k for k, v in sp.MODE_NAMES.items()}
    for fw_name in accepted:
        mode_int = name_to_int.get(fw_name)
        if mode_int is None:
            continue                       # covered by test_every_firmware_flight_mode_has_a_name
        assert mode_int not in sp.MODE_NOT_SETTABLE, (
            f'{fw_name} is in MODE_NOT_SETTABLE but the firmware ACCEPTS it -- '
            f'we are refusing a mode we could enter')
    for mode_int in sp.MODE_NOT_SETTABLE:
        fw_name = sp.MODE_NAMES.get(mode_int)
        if fw_name:
            assert fw_name not in accepted, (
                f'{fw_name} is settable on the board but we list it NOT_SETTABLE')


# --------------------------------------------------------------------------- #
#  Command ids other than 31000                                                 #
# --------------------------------------------------------------------------- #

def test_the_other_command_ids_are_still_what_we_send():
    """Only SROT_MOVE was pinned. A wrong id is answered UNSUPPORTED at best; at
    worst it is a DIFFERENT implemented command."""
    src = _read('src', 'comms', 'mav_commands.cpp')
    for name, value in (('MAV_CMD_USER_1', sp.CMD_USER_1),
                        ('MAV_CMD_USER_2', sp.CMD_USER_2),
                        ('MAV_CMD_USER_3', sp.CMD_USER_3),
                        ('MAV_CMD_USER_4', sp.CMD_USER_4),
                        ('MAV_CMD_USER_5', sp.CMD_USER_5)):
        assert name in src, f'{name} no longer dispatched by the firmware'
    common = _read('lib', 'mavlink', 'common', 'common.h')
    for enum_name, ours in (('MAV_CMD_DO_SET_SERVO', sp.CMD_DO_SET_SERVO),
                            ('MAV_CMD_DO_SET_RELAY', sp.CMD_DO_SET_RELAY)):
        m = re.search(rf'{enum_name}\s*=\s*(\d+)', common)
        if m:
            assert int(m.group(1)) == ours, f'{enum_name} is {m.group(1)}, we send {ours}'


# --------------------------------------------------------------------------- #
#  NAMED_VALUE_FLOAT names                                                      #
# --------------------------------------------------------------------------- #

def test_the_named_values_we_read_are_still_emitted():
    """A renamed NAMED_VALUE_FLOAT is COMPLETELY silent: `_named_value()` returns
    None forever and `telemetry()` reports the sensor as absent. LEAK is in this
    list -- "no leak reported" and "we stopped listening for leaks" look identical.

    This asserts on SOURCE TEXT, which this file's preamble argues against. The
    exception is deliberate and narrow: for message NAMES there is no runtime value
    to compare -- a rename IS a source-text change, and grep is the only instrument
    that can see it. It does not assert the value is ever SENT (DEPTH_ERR/DEPTH_OUT
    sit inside a conditional), only that the name still exists to be sent.
    """
    src = _read('src', 'comms', 'mav_stream.cpp')
    for name in ('LEAK', 'WTEMP', 'GAIN', 'KILL', 'MAGACC', 'DEPTH_ERR', 'DEPTH_OUT'):
        assert re.search(rf'"{name}"', src), (
            f'the firmware no longer emits NAMED_VALUE_FLOAT "{name}", but srot_fc '
            f'still reads it -- that sensor will silently read as absent forever')


def test_the_flow_uplink_contract_matches_the_fused_distance_build():
    """The camera flow is refused without a word when any of these drift: the
    board counts a rejection and the host goes on saying it is sending."""
    stream = _read('src', 'comms', 'mav_stream.cpp')
    assert f'"{sp.FLOW_INGEST_NAME}"' in stream
    task = _read('src', 'tasks', 'task_mavlink.cpp')
    gate = re.search(r'#ifdef SROT_FUSED_DISTANCE(.*?)#else', task, re.S).group(1)
    assert 'companion_compid = MAV_COMP_ID_CAMERA' in gate
    assert sp.FLOW_SOURCE_COMPID == 100          # MAV_COMP_ID_CAMERA in the dialect
    rx = _read('src', 'comms', 'vision_speed_bench.h')
    age_us = int(re.search(r'maxAgeUs\s*=\s*(\d+)', rx).group(1))
    assert age_us == round(sp.FLOW_MAX_AGE_S * 1e6)
    fused = _read('src', 'control', 'fused_distance.h')
    settle_us = int(re.search(r'settle_age_us\s*=\s*(\d+)', fused).group(1))
    # What the board can still steer on is sent; its own settling gate is the stricter one.
    assert settle_us < sp.FLOW_CONTROL_MAX_AGE_S * 1e6 <= age_us - 50000
    assert sp.BOARD_SUPPORT['flow_uplink'][0] == 'experimental', (
        'FLOW_CAP is still only in a build with SROT_FUSED_DISTANCE')
    assert re.search(r'#ifdef SROT_FUSED_DISTANCE\s*\n\s*(?:sendNamed\(now, |diagnostic\()"FLOW_CAP"', stream)


def test_measured_distance_limits_match_the_firmware():
    cfg = _read('include', 'config.h')
    for name, ours in (
        ('SROT_DIST_MAX_M', sp.DIST_MAX_M),
        ('SROT_DIST_MAX_SPEED_MPS', sp.DIST_MAX_SPEED_MPS),
        ('SROT_DIST_MAX_TIMEOUT_S', sp.DIST_MAX_TIMEOUT_S),
        ('SROT_DIST_MAX_CURVE_DPS', sp.DIST_MAX_CURVE_DPS),
    ):
        match = re.search(rf'^\s*#define\s+{name}\s+([\d.]+)f?', cfg, re.M)
        assert match, name
        assert float(match.group(1)) == ours, name

def test_the_manual_control_extension_bits_match_the_firmware():
    """A wrong bit sends a pitch the board reads as roll, or as nothing."""
    axes = _read('src', 'comms', 'manual_axes.h')
    bit = lambda name: int(re.search(  # noqa: E731
        rf'{name}\s*=\s*(0x[0-9A-Fa-f]+)', axes).group(1), 16)
    assert bit('EXT_PITCH') == sp.MC_EXT_PITCH
    assert bit('EXT_ROLL') == sp.MC_EXT_ROLL
    stream = _read('src', 'comms', 'mav_stream.cpp')
    assert f'"{sp.MANUAL_EXT_NAME}"' in stream
    # The one sender whose stick the board does not scale has to be us.
    ours = lambda name: int(re.search(rf'{name}\s*=\s*(\d+)', axes).group(1))  # noqa: E731
    assert ours('COMPANION_SYSID') == sp.SOURCE_SYSID
    assert ours('COMPANION_COMPID') == sp.SOURCE_COMPID
    assert sp.BOARD_SUPPORT['manual_pitch_roll'][0] == 'stock'


# --------------------------------------------------------------------------- #
#  The GCS-failsafe identity coupling                                           #
# --------------------------------------------------------------------------- #

def test_our_source_ids_match_the_firmware_failsafe_defaults():
    """FS_GCS_SYSID/FS_GCS_COMPID scope the board's GCS failsafe to US specifically.
    If they and our SOURCE_* diverge, the board stops counting our heartbeats and
    SURFACES mid-mission -- which on the deck looks exactly like a link fault, not
    like a config mismatch."""
    src = _read('src', 'comms', 'params.cpp')
    for pname, ours in (('FS_GCS_SYSID', sp.SOURCE_SYSID),
                        ('FS_GCS_COMPID', sp.SOURCE_COMPID)):
        m = re.search(rf'"{pname}"[^}}]*?(\d+)\.0f', src)
        if m is None:
            continue                       # spelled differently; the grep is the guard
        assert int(m.group(1)) == ours, (
            f'firmware {pname} defaults to {m.group(1)} but we present as {ours}; '
            f'the board will not recognise our heartbeat and will surface')


# --------------------------------------------------------------------------- #
#  SERVOn_FUNCTION -- the payload identity enum, mirrored in THREE repos         #
# --------------------------------------------------------------------------- #

_FUNCS = (('NONE', 'PCA_FUNC_NONE'), ('TORPEDO', 'PCA_FUNC_TORPEDO'),
          ('DROPPER', 'PCA_FUNC_DROPPER'), ('GRIPPER', 'PCA_FUNC_GRIPPER'),
          ('LIGHT', 'PCA_FUNC_LIGHT'), ('CAMERA', 'PCA_FUNC_CAMERA'),
          ('AUX', 'PCA_FUNC_AUX'))


def test_servo_function_enum_matches_the_firmware():
    cfg = _read('include', 'config.h')
    for fw_suffix, host_attr in _FUNCS:
        fw = _define(cfg, f'SROT_SERVO_FUNC_{fw_suffix}')
        assert fw is not None, f'SROT_SERVO_FUNC_{fw_suffix} missing from config.h'
        assert fw == getattr(sp, host_attr), (
            f'SROT_SERVO_FUNC_{fw_suffix}={fw} but {host_attr}={getattr(sp, host_attr)} '
            f'-- a payload would be mislabelled')


def test_the_firmware_defines_no_payload_function_we_lack():
    """The append-only guard. A firmware that gains SROT_SERVO_FUNC_SONAR while we
    do not know about it renders that channel as an unknown integer -- and worse,
    someone inserting a value in the middle renames every payload after it."""
    cfg = _read('include', 'config.h')
    fw_names = set(re.findall(r'#define\s+SROT_SERVO_FUNC_(\w+)', cfg))
    fw_names.discard('MAX')                # a bound, not a value
    ours = {n for n, _ in _FUNCS}
    assert fw_names <= ours, (
        f'firmware defines payload functions we do not mirror: {sorted(fw_names - ours)}')


def test_bondor_mirrors_the_same_payload_function_enum():
    """Bondor is the THIRD copy and the only edge with no automated check of its own
    (its gate is `npm run typecheck`, which cannot see the firmware). arati_ws
    referees a constant it does not own, because otherwise nothing does.

    Skips cleanly when the ground-station repo is not checked out.
    """
    gs = _FW.parent / 'srot-ground-station' / 'bondor' / 'src' / 'shared' / 'protocol.ts'
    if not gs.is_file():
        pytest.skip('Bondor repo not checked out beside this workspace')
    text = gs.read_text(errors='ignore')
    if 'SERVO_FUNC' not in text:
        pytest.skip('Bondor has not adopted the payload-function enum yet')
    # Match the whole `{ ... }` entry containing the name, then pull `value` out of
    # it -- so reordering the keys (prettier, a hand-edit) cannot make a present enum
    # look missing. An order-dependent regex here would fail as "Bondor is missing
    # TORPEDO", sending someone to look for a deleted constant that is right there.
    for fw_suffix, host_attr in _FUNCS:
        entry = re.search(rf"\{{[^{{}}]*name:\s*'{fw_suffix}'[^{{}}]*\}}", text)
        assert entry, f'Bondor is missing payload function {fw_suffix}'
        m = re.search(r'value:\s*(\d+)', entry.group(0))
        assert m, f"Bondor's {fw_suffix} entry has no value: {entry.group(0)}"
        assert int(m.group(1)) == getattr(sp, host_attr), (
            f'Bondor has {fw_suffix}={m.group(1)}, we have {getattr(sp, host_attr)}')


def test_bondor_warns_at_least_as_early_as_we_refuse():
    """Bondor's pre-dive banner must not be more permissive than our arming gate.

    Bondor cannot refuse a command -- it is the pilot's console, not an autonomy gate --
    so its ONE job on this constant is to show the operator what is in the hull. If its
    threshold sits below ours, there is a band of firmware revisions that we refuse to
    arm against and it displays as fine, and nobody sees the problem until the hull is
    in the water.

    The band is not hypothetical. Rev 10 is the yaw-sense fix: below it, `ATTITUDE.yaw`
    is INVERTED, STABILIZE spins the hull, and absolute MOVE_TURN targets mean the
    opposite of what they say (firmware config.h rev-10 note, measured in water
    2026-08-07).

    We referee a constant we do not own for the same reason the payload-function test
    above does: Bondor's own gate is `npm run typecheck`, which cannot see either of the
    other two repos.
    """
    gs = _FW.parent / 'srot-ground-station' / 'bondor' / 'src' / 'shared' / 'protocol.ts'
    if not gs.is_file():
        pytest.skip('Bondor repo not checked out beside this workspace')
    text = gs.read_text(errors='ignore')
    m = re.search(r'FW_BEHAVIOUR_REV_REQUIRED\s*=\s*(\d+)', text)
    assert m, 'Bondor must define FW_BEHAVIOUR_REV_REQUIRED'
    assert int(m.group(1)) >= sp.FW_BEHAVIOUR_REV_REQUIRED, (
        f'Bondor warns below rev {m.group(1)} but we refuse to arm below '
        f'{sp.FW_BEHAVIOUR_REV_REQUIRED}: revisions {m.group(1)}..'
        f'{sp.FW_BEHAVIOUR_REV_REQUIRED - 1} display as fine and are refused by us. '
        f'Rev 10 in that band inverts yaw sense.')


def test_frame_reverse_still_defaults_off():
    """The one class of firmware change this whole file is blind to: a PARAM DEFAULT.

    Rev 7 shipped `FRAME_REVERSE`, which negates all six axis demands immediately before
    the mixer -- every MANUAL_CONTROL axis and every SROT_MOVE primitive inverted. The
    drift suite passed clean through that release, correctly: no wire constant moved.

    It is safe only because `DEF_FRAME_REVERSE` is 0, so a stock board behaves exactly
    like rev <= 6 and the `FW_BEHAVIOUR_REV` gate stays honest. If the firmware ever ships
    it defaulting ON, that reasoning collapses silently -- a freshly-erased board would
    drive backwards with nothing in any log and a green test suite.

    (Our own hull sets it to 1 in NVS. That is a stored value this test cannot see and is
    not trying to: the check for it is a param read before arming, documented in
    srot-integration.md "Rev 7: FRAME_REVERSE changes what MOT_n_DIRECTION should be".)
    """
    cfg = _read('include', 'config.h')
    m = re.search(r'^\s*#define\s+DEF_FRAME_REVERSE\s+([\d.]+)f?', cfg, re.M)
    if not m:
        pytest.skip('firmware predates FRAME_REVERSE (added rev 7, 83ef62e)')
    assert float(m.group(1)) == 0.0, (
        f'DEF_FRAME_REVERSE is now {m.group(1)} -- the firmware defaults to INVERTED axes. '
        f'A fresh board no longer matches rev <= 6 behaviour, so FW_BEHAVIOUR_REV_REQUIRED '
        f'must be raised to the rev that made the change, and every axis re-verified.')


def test_yaw_ref_state_enum_matches_the_firmware():
    """YAW_REF carries `yaw_ref::State` as a float. The VALUES are the contract -- a
    reordered enum would silently turn REFUSED_FIELD into LOCKED and let us send an
    absolute turn against a boot-relative heading, which completes normally on the
    wrong bearing. Nothing raises; the vehicle just goes the wrong way."""
    src = _read('src', 'control', 'yaw_ref.h')
    body = re.search(r'enum class State\s*:\s*uint8_t\s*\{(.*?)\}', src, re.S)
    assert body, 'yaw_ref::State not found -- firmware predates YAW_REF (rev 9)'
    # Implicit C enum numbering: IDLE = 0 then +1 each.
    names = re.findall(r'^\s*([A-Z_]+)\s*(?:=\s*(\d+))?\s*,', body.group(1), re.M)
    fw = {}
    nxt = 0
    for name, explicit in names:
        nxt = int(explicit) if explicit else nxt
        fw[name] = nxt
        nxt += 1
    for name, ours in (('IDLE', sp.YAW_REF_IDLE), ('SAMPLING', sp.YAW_REF_SAMPLING),
                       ('LOCKED', sp.YAW_REF_LOCKED),
                       ('REFUSED_CAL', sp.YAW_REF_REFUSED_CAL),
                       ('REFUSED_FIELD', sp.YAW_REF_REFUSED_FIELD),
                       ('REFUSED_NOISE', sp.YAW_REF_REFUSED_NOISE)):
        assert fw.get(name) == ours, \
            f'yaw_ref::State::{name} is {fw.get(name)} in firmware, we have {ours}'
    # Every firmware state must have a human-readable name, or an unrecognised value
    # reaches the operator as a bare integer at exactly the wrong moment.
    for name, val in fw.items():
        assert val in sp.YAW_REF_NAMES, f'no YAW_REF_NAMES entry for {name}={val}'


def test_depth_p_default_matches_the_firmware():
    """The arming guard converts DEPTH_CMD back to metres through DEPTH_P, falling
    back to this when the board never answered the param read. If the firmware default
    moves and ours does not, the fallback silently applies the wrong threshold to the
    one check standing between a phantom baro and full vertical thrust."""
    cfg = _read('include', 'config.h')
    m = re.search(r'#define\s+DEF_DEPTH_P\s+([\d.]+)f?', cfg)
    assert m, 'DEF_DEPTH_P not found in include/config.h'
    assert float(m.group(1)) == sp.DEPTH_P_DEFAULT, (
        f'firmware DEF_DEPTH_P is {m.group(1)}, we assume {sp.DEPTH_P_DEFAULT}')


def test_the_companion_link_baud_matches_the_firmware():
    """Baud is a WIRE constant, and the two sides must move together.

    The failure is a dead link with no error. Opening the port at a baud the
    board is not using does not raise: `pymavlink` connects, the UART clocks in
    garbage, and every frame fails its CRC. The symptom is `BAD_DATA` and a
    vehicle that never heartbeats -- which reads as a broken cable, a dead
    board, or a firmware crash, and is none of them.

    The host side is SROT_BAUD, the router's `Baud` and the link meter, all one
    constant; this compares it with the env Kutum flashes. 1 Mbaud and 460800
    were tried on 2026-12-14 and corrupted frames through the CH340 (#720).
    """
    from arati_manager.connection_config import SROT_BAUD

    env, fw = _vehicle_baud()
    assert fw is not None, 'MAVLINK_BAUD(_FAST) not found in the firmware config.h'
    assert SROT_BAUD == fw, (
        f'host SROT_BAUD={SROT_BAUD} but the firmware {env} build runs at {fw}. '
        f'The port opens either way and every frame fails CRC -- BAD_DATA, no '
        f'heartbeat, no exception. Change both sides in the same session.')

def test_the_serial_transport_is_still_a_real_uart():
    """The premise under the baud pin, asserted rather than remembered.

    If the board ever moves to a chip with native USB (or MAVLINK_SERIAL is
    pointed at a USB CDC), baud stops meaning anything on the wire and the
    change above stops being worth making. That would be a silent change of
    premise, so it is pinned here beside the number it justifies.
    """
    ini = _read('platformio.ini')
    m = re.search(r'^\s*board\s*=\s*(\S+)', ini, re.M)
    assert m, 'no `board =` in platformio.ini'
    assert m.group(1) == 'esp32doit-devkit-v1', (
        f'the board is now {m.group(1)!r}. If it has native USB the CH340 is '
        f'out of the path and MAVLINK_BAUD no longer bounds wire time -- '
        f're-derive the 0.6 argument before acting on it.')
    cfg = _read('include', 'config.h')
    assert re.search(r'#define\s+MAVLINK_SERIAL\s+Serial\b', cfg), (
        'MAVLINK_SERIAL is no longer UART0 (`Serial`) -- the transport changed')


# ── What the board supports, one table, checked against its source (#611) ──────

def test_every_board_capability_has_one_known_state():
    assert sp.BOARD_SUPPORT, 'the support table is empty'
    for name, (state, source, _note) in sp.BOARD_SUPPORT.items():
        assert state in sp.SUPPORT_STATES, f'{name}: unknown state {state!r}'
        assert source, f'{name}: no firmware source named'


def test_a_stored_line_is_swum_only_by_the_move_that_names_it():
    """mission.cpp keeps an item array, and nothing outside it reads one back but SROT_MOVE type 12: asked for with the line's check, and read with it again."""
    assert sp.BOARD_SUPPORT['swim_a_line'][0] == 'experimental'
    readers = [p.name for p in _FW.joinpath('src').rglob('*.cpp') if p.name != 'mission.cpp'
               and re.search(r'mission::(getItem|path)\(', p.read_text(errors='replace'))]
    assert sorted(readers) == ['mav_commands.cpp', 'movement.cpp'], readers
    config = (_FW / 'include/config.h').read_text()
    assert int(re.search(r'#define SROT_MOVE_PATH_WIRE\s+(\d+)', config).group(1)) == sp.MOVE_PATH


def test_the_stock_move_types_are_the_dispatch_range():
    assert set(range(_stock_last_wire_type() + 1)) == set(sp.VALID_MOVE_TYPES)
    assert sp.BOARD_SUPPORT['srot_move'][0] == 'stock'
    # Measured distance rides its own wire type, which stock firmware DENIES.
    dist = _define(_read('include', 'config.h'), 'SROT_MOVE_DIST_WIRE')
    if dist is not None:
        assert dist == sp.MOVE_DIST
    assert sp.MOVE_DIST not in sp.VALID_MOVE_TYPES
    assert sp.BOARD_SUPPORT['measured_distance'][0] == 'experimental'


def test_stunts_and_the_pattern_are_handled_but_not_exposed():
    src = _read('src', 'comms', 'mav_commands.cpp')
    for c in ('MAV_CMD_USER_1', 'MAV_CMD_USER_2', 'MAV_CMD_USER_3', 'MAV_CMD_USER_4'):
        assert f'case {c}' in src, f'{c} no longer dispatched'
    for name in ('axis_stunt', 'fixed_pattern'):
        assert sp.BOARD_SUPPORT[name][0] == 'stock_not_exposed'


def test_only_the_line_is_uploaded_as_a_mission():
    """One writer of the board's item array: two would swim each other's points. An upload's ACK says stored, never swum."""
    root = Path(__file__).resolve().parents[2]
    hits = [p.name for pkg in ('arati_control', 'arati_manager', 'arati_planner')
            for p in (root / pkg / pkg).rglob('*.py')
            if re.search(r'mission_(count|item_int|item)_send', p.read_text())]
    assert hits == ['srot_line.py'], hits


def test_every_named_channel_the_board_sends_has_a_host_reader():
    """The inventory of #615: each NAMED_VALUE_FLOAT the firmware streams is
    read by a module that runs, not by a test alone. A channel nobody reads is
    data the board spends link on for nothing, or a sense we forgot we had."""
    # Rate-limited channels go through diagnostic(name, v) since srot #159.
    sent = set(re.findall(r'(?:sendNamed\(\s*\w+\s*,|diagnostic\()\s*"([A-Z0-9_]+)"',
                          _read('src', 'comms', 'mav_stream.cpp')))
    assert len(sent) >= 30, sent                       # the scan itself still works
    src = Path(__file__).resolve().parents[2]
    host = '\n'.join(p.read_text(errors='ignore') for p in src.rglob('*.py')
                     if '/test/' not in p.as_posix())
    unread = sorted(n for n in sent if not re.search(rf"""['"]{n}['"]""", host))
    assert not unread, f'the board sends these and no host module reads them: {unread}'


def test_move_type_names_cover_the_firmware_enum():
    """MV_TYPE reports movement::Type; /arati/move_report names it (#615)."""
    hdr = _read('src', 'control', 'movement.h')
    body = re.search(r'enum\s+class\s+Type\s*[^{]*\{([^}]*)\}', hdr, re.S).group(1)
    names = [n.strip().split('=')[0].strip() for n in body.split(',') if n.strip()]
    assert sorted(sp.MV_TYPE_NAMES) == list(range(1, len(names))), names


def test_the_boards_seven_thruster_frame_is_our_cad_geometry():
    """FRAME_CLASS 3 (srot-control-board#125) and `geometric_allocation.THRUSTERS`
    are two copies of one CAD read. The board mixes with its copy and the host
    plans with ours, so a thruster moved in one and not the other is a hull the
    two disagree about. The board's axes are x sway, y surge, z heave; ours are
    the STEP's, x sway, y heave, z surge."""
    from arati_control.geometric_allocation import THRUSTERS
    frames = _read('src', 'control', 'frames.h')
    table = re.search(r'ARATI7_T\[7\]\s*=\s*\{(.*?)\n\};', frames, re.S)
    if table is None:
        pytest.skip('This firmware predates the seven-thruster frame')
    num = r'(-?\d+\.\d+)f'
    rows = re.findall(
        r'\{\s*"(\w+)",\s*\{\s*' + num + r',\s*' + num + r',\s*' + num + r'\s*\},\s*'
        r'\{\s*' + num + r',\s*' + num + r',\s*' + num + r'\s*\}\s*\}', table.group(1))
    assert len(rows) == 7 == len(THRUSTERS)
    board = [([float(x), float(y), float(z)], [float(ax), float(ay), float(az)])
             for _name, x, y, z, ax, ay, az in rows]
    # The two tables name and order their thrusters differently, so each of ours
    # is matched to the board's by where it is. Swapping y and z alone would turn
    # a right-handed frame left-handed; the board's x is ours negated.
    used = set()
    for name, pos, axis in THRUSTERS:
        ours_pos = [-pos[0], pos[2], pos[1]]
        ours_axis = [-axis[0], axis[2], axis[1]]
        near = [i for i, (bpos, _a) in enumerate(board)
                if all(abs(b - o) < 2e-5 for b, o in zip(bpos, ours_pos))]
        assert len(near) == 1, f'{name} at {ours_pos} m (board frame): the board has {near}'
        used.add(near[0])
        # Which way along its line a thruster pushes is MOT_n_DIRECTION's, set
        # against the vehicle, so the line is compared and not its sign.
        baxis = board[near[0]][1]
        dot = sum(b * o for b, o in zip(baxis, ours_axis))
        assert abs(abs(dot) - 1.0) < 1e-6, f'{name}: board axis {baxis}, host {ours_axis}'
    assert len(used) == 7


# The output each of our thrusters is on, in frame 4 (THRUSTER_MAP.md, owner
# numbering): M1 bow vertical ... M7 port mid-body vertical, M8 disabled.
ARATI_OUTPUT = {'vertical_b': 1, 'lateral_b': 2, 'lateral_a': 3, 'vertical_a': 4,
                   'axial': 5, 'roll_b': 6, 'roll_a': 7}


def test_frame_four_is_our_cad_geometry_with_the_bow_at_minus_z():
    """FRAME_CLASS 4 (`arati`, the frame the vehicle flies) against
    `geometric_allocation.THRUSTERS`. The board's axes are x starboard, y bow,
    z up; with the axial pusher at the stern that is ours as (x, -z, y), a
    proper rotation, and `hull_geometry.yaml` `frame.bow` says -z. Each of our
    thrusters must sit on the board's output ARATI_OUTPUT names, so a
    channel moved on the board and not here fails by name."""
    from arati_control.geometric_allocation import THRUSTERS
    frames = _read('src', 'control', 'frames.h')
    # srot #172 renamed the table from TORPEDO7_T; a class 4 with neither name
    # is a rename this test must hear about, not a firmware to skip.
    table = re.search(r'(?:ARATI|TORPEDO7)_T\[7\]\s*=\s*\{(.*?)\n\};', frames, re.S)
    if table is None:
        assert not re.search(r'CLASS_\w+\s*=\s*4\b', frames), 'frame 4 exists but its table was not found'
        pytest.skip('This firmware predates frame 4')
    num = r'(-?\d+(?:\.\d+)?)f?'
    rows = re.findall(
        r'\{\s*"(\w+)",\s*\{\s*' + num + r',\s*' + num + r',\s*' + num + r'\s*\},\s*'
        r'\{\s*' + num + r',\s*' + num + r',\s*' + num + r'\s*\}\s*\}', table.group(1))
    assert len(rows) == 7 == len(THRUSTERS)
    for name, pos, axis in THRUSTERS:
        ours_pos = [pos[0], -pos[2], pos[1]]
        ours_axis = [axis[0], -axis[2], axis[1]]
        near = [i for i, r in enumerate(rows)
                if all(abs(float(b) - o) < 2e-5 for b, o in zip(r[1:4], ours_pos))]
        assert near == [ARATI_OUTPUT[name] - 1], (
            f'{name} at {ours_pos} m (board frame) is output {[i + 1 for i in near]}, '
            f'expected M{ARATI_OUTPUT[name]}')
        baxis = [float(v) for v in rows[near[0]][4:7]]
        assert abs(abs(sum(b * o for b, o in zip(baxis, ours_axis))) - 1.0) < 1e-6, name


def test_the_geometry_file_puts_the_bow_where_frame_four_does():
    import yaml
    frame = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config'
                            / 'hull_geometry.yaml').read_text())['frame']
    assert frame['bow'] == '-z' and frame['starboard'] == '+x'


def test_the_pico_link_protocol_is_the_boards():
    """The board arms only with a Pico on TL_PROTOCOL_REV; bringup_check grades
    PIC_PROTO against our copy of it."""
    proto = _FW / 'shared' / 'thruster_link_proto.h'
    if not proto.is_file():
        pytest.skip('This firmware predates the shared thruster link header')
    m = re.search(r'#define\s+TL_PROTOCOL_REV\s+(\d+)', proto.read_text())
    assert m and int(m.group(1)) == sp.PICO_PROTOCOL_REV


def test_the_stick_holder_is_packed_as_we_unpack_it():
    """PILOT_SRC: system * 256 + component, only while that sender is fresh."""
    stream = _read('src', 'comms', 'mav_stream.cpp')
    assert f'"{sp.PILOT_SRC_NAME}"' in stream
    assert re.search(r'pilot_src_sys\) << 8\) \| s\.pilot_src_comp\) : NAN', stream)


def test_ctrl_trace_layout_matches_the_firmware():
    """The water-test review decodes CTRL_TRACE by index; a moved field would
    report the wrong signal with a plausible value."""
    if _FW is None:
        pytest.skip('firmware checkout not found')
    h = (_FW / 'include' / 'control_trace.h').read_text()
    assert int(re.search(r'constexpr uint16_t ID = (\d+);', h).group(1)) == sp.CTRL_TRACE_ARRAY_ID
    assert re.search(r'data\[13\] = (\d+);', h).group(1) == str(sp.CTRL_TRACE_SCHEMA)
    f = sp.CTRL_TRACE_FIELDS
    single = {'depth_target': 'depthTarget', 'depth': 'depth', 'depth_output': 'depthOutput',
              'mask': 'mask'}
    for name, var in single.items():
        assert re.search(r'data\[%d\] = %s;' % (f[name][0], var), h), name
    for name, (start, var) in {'rate_target': (8, 'c.rates'), 'angle_target': (21, 'c.angle'),
                               'output': (24, 'c.output')}.items():
        assert f[name][0] == start and re.search(r'data\[%d\+i\] = %s\[i\];' % (start, var), h), name
    for i, v in enumerate(('gx', 'gy', 'gz')):
        assert re.search(r'data\[%d\] = %s;' % (f['gyro'][0] + i, v), h)
    for i, v in enumerate(('roll', 'pitch', 'yaw')):
        assert re.search(r'data\[%d\] = %s;' % (f['attitude'][0] + i, v), h)


def test_the_hold_record_is_laid_out_as_we_read_it():
    """PH_REC is read by position: a field moved on the board would put one hold's state
    on another's anchor, both plausible."""
    from arati_control.fc.srot_uplink import SrotUplink
    h = _read('src', 'control', 'hold_record.h')
    assert int(re.search(r'FORMAT = (\d+);', h).group(1)) == sp.HOLD_RECORD_FORMAT
    assert int(re.search(r'FIELDS = (\d+);', h).group(1)) == sp.HOLD_RECORD_FIELDS
    evidence = re.search(r'enum class Evidence[^{]*\{([^}]*)\}', h).group(1)
    assert [n.lower() for n in re.findall(r'(\w+) = \d', evidence)] == list(sp.HOLD_EVIDENCE)
    at = {m.group(2): int(m.group(1)) for m in re.finditer(r'out\[(\d+)\] = [^;]*?s\.(\w+)', h)}
    data = [0.0] * sp.HOLD_RECORD_FIELDS
    data[0] = float(sp.HOLD_RECORD_FORMAT)
    for name, value in (('invocation', 11), ('anchor', 12), ('reacquisitions', 13), ('kind', 2),
                        ('state', 1), ('loss', 4), ('sigma_m', 0.5)):
        data[at[name]] = float(value)
    data[11], data[12] = 2.0, 7.0                       # capture, high half first
    assert re.search(r'out\[11\] = float\(\(s\.capture_us / half\)', h)
    assert re.search(r'out\[12\] = float\(s\.capture_us % half\)', h)
    up = SrotUplink.__new__(SrotUplink)
    up.note_hold_record(type('M', (), {'data': data}))
    got = up.hold_report()
    assert (got['invocation'], got['anchor'], got['reacquisitions']) == (11, 12, 13)
    assert (got['kind'], got['state'], got['loss'], got['sigma_m']) == \
        ('hold_move', 'holding', 'uncertainty', 0.5)
    assert got['capture_board_s'] == ((2 << 24) + 7) * 1e-6


def test_nav_timing_layout_matches_the_firmware():
    """The review decodes the packed health window by position; a moved, added or
    renamed field would grade the wrong counter. The firmware's own fixture holds
    its list to Window::field(); this holds ours to that list."""
    listing = _FW / 'docs' / 'NAV_TIMING_FIELDS.txt'
    if not listing.is_file():
        pytest.skip('This firmware predates NAV_TIMING (srot #202)')
    names = tuple(line.strip() for line in listing.read_text().splitlines()
                  if line.strip() and not line.startswith('#'))
    assert names == sp.NAV_TIMING_FIELDS
    h = _read('src', 'drivers', 'nav_timing.h')
    assert int(re.search(r'packedId = (\d+);', h).group(1)) == sp.NAV_TIMING_ARRAY_ID
    assert int(re.search(r'packedSchema = (\d+);', h).group(1)) == sp.NAV_TIMING_SCHEMA
    assert int(re.search(r'packedFields = (\d+);', h).group(1)) == sp.NAV_TIMING_PART_FIELDS


def test_a_nav_timing_part_decodes_by_position():
    data = [float(sp.NAV_TIMING_SCHEMA), 1.0] + [float(i) for i in range(56)]
    got = sp.nav_timing_part(data)
    assert got[sp.NAV_TIMING_FIELDS[56]] == 0.0 and got[sp.NAV_TIMING_FIELDS[111]] == 55.0
    assert sp.nav_timing_part([2.0, 0.0] + [0.0] * 56) == {}


def test_move_defaults_match_the_firmware():
    """The ACK budget of every board move is sized from these. A host copy at twice the
    firmware's dive rate gave each dive half the time it takes (0.20 against 0.10 m/s
    until 2026-12-18)."""
    cfg = _read('include', 'config.h')
    for name, ours in (('MOVE_DEPTH_RATE', sp.MOVE_DEPTH_RATE),
                       ('MOVE_YAW_RATE', sp.MOVE_YAW_RATE),
                       ('MOVE_CRUISE_MAX', sp.MOVE_CRUISE_MAX)):
        m = re.search(rf'#define\s+DEF_{name}\s+([\d.]+)f?', cfg)
        assert m, f'DEF_{name} not found in include/config.h'
        assert float(m.group(1)) == ours, f'firmware DEF_{name} is {m.group(1)}, we assume {ours}'


def test_no_named_channel_is_longer_than_the_wire_carries():
    """NAMED_VALUE_FLOAT.name is 10 characters and the board does not shorten its own
    string, so a longer name arrives cut and the host looks for one that never comes
    (DEPTH_TRIM_L reached the wire as DEPTH_TRIM, 2026-12-18). BARO_HEALTH is the one
    old exception, read as sp.NAME_BARO_HEALTH."""
    sent = set(re.findall(r'(?:sendNamed\(\s*\w+\s*,|diagnostic\()\s*"([A-Z0-9_]+)"',
                          _read('src', 'comms', 'mav_stream.cpp')))
    long = sorted(n for n in sent if len(n) > 10 and n != 'BARO_HEALTH')
    assert not long, f'cut to 10 characters on the wire: {long}'


def test_velocity_ingest_counts_are_the_firmware_names():
    """VEL_OK / VEL_REJ (#602): a renamed counter would leave the status saying
    nothing about a board that rejects every sample."""
    if _FW is None:
        pytest.skip('firmware checkout not found')
    src = (_FW / 'src' / 'tasks' / 'task_mavlink.cpp').read_text()
    assert f'ok_name[10] = "{sp.VEL_ACCEPTED_NAME}"' in src
    assert f'reject_name[10] = "{sp.VEL_REJECTED_NAME}"' in src
    assert 'mavlink_msg_named_value_int_pack' in src
def test_kill_state_values_match_the_firmware():
    """KILL_ST's four values are the firmware's power_witness states (srot #219); a
    renumbered state would read a cut as clear."""
    if _FW is None:
        pytest.skip('firmware checkout not found')
    h = (_FW / 'src' / 'control' / 'power_witness.h').read_text()
    m = re.search(r'constexpr int CLEAR = (\d+), CUT = (\d+), UNKNOWN = (\d+);', h)
    assert m and tuple(map(int, m.groups())) == (sp.KILL_ST_CLEAR, sp.KILL_ST_CUT, sp.KILL_ST_UNKNOWN)
    assert int(re.search(r'constexpr int WITNESSED = (\d+);', h).group(1)) == sp.KILL_ST_WITNESSED
    stream = (_FW / 'src' / 'comms' / 'mav_stream.cpp').read_text()
    assert f'"{sp.KILL_ST_NAME}"' in stream and f'"{sp.KILL_INH_NAME}"' in stream


def test_the_camera_sample_variance_floor_matches_the_estimator():
    src = _read('src', 'control', 'velocity_estimator.h')
    m = re.search(r'float sample_var_floor\s*=\s*([0-9.eE+-]+)f', src)
    assert m, 'sample_var_floor not found in velocity_estimator.h'
    assert float(m.group(1)) == sp.VEL_SAMPLE_VAR_FLOOR


def test_the_routers_wait_outlasts_the_boards_own_surfacing():
    """kutum's srot-router-hold keeps the port closed while a board that lost its host
    surfaces: silence, then the climb from its depth floor, then the hold at the top."""
    cfg = _read('include', 'config.h')
    value = lambda name: float(re.search(  # noqa: E731
        rf'#define\s+{name}\s+([\d.]+)f?', cfg).group(1))
    needs = (value('GCS_FAILSAFE_MS') / 1000.0
             + value('SROT_MOVE_MAX_DEPTH_M') / value('SURFACE_ASCENT_M_S')
             + value('FS_SURFACE_HOLD_MS') / 1000.0)
    hold = Path(__file__).resolve().parents[3] / 'kutum/system/systemd/srot-router-hold'
    assert needs <= int(re.search(r'HOLD=\$\{3:-(\d+)\}', hold.read_text()).group(1))
