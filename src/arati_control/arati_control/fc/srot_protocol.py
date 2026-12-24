#!/usr/bin/env python3
"""SROT wire protocol -- the SINGLE source of the SROT/Hengla MAVLink constants.

These ids and codes are already hand-mirrored in three other places: the ESP32
firmware (`srot-control-board`), Bondor's `bondor/src/shared/protocol.ts`, and the
SROT docs (`JETSON_COMMS.md`). This module is `arati_ws`'s ONE copy -- every
SROT-specific number lives here so a firmware rev is a one-file update, never a
magic-number hunt across `srot_fc.py`.

Nothing here imports pymavlink or ROS: it is pure data + pure conversion helpers,
so it unit-tests without hardware. `srot_fc.py` is the only consumer.

References (all under Arati_others/srot-control-board/):
  JETSON_COMMS.md  -- the authoritative wire contract (cmd 31000, modes, telemetry)
  ALGORITHMS.md    -- control semantics behind the numbers
  PARAMETERS.md    -- MOVE_* defaults, GAIN, MAG_YAW_REF
"""

from __future__ import annotations

import math
import re

# ---------------------------------------------------------------------- #
#  Link identity (JETSON_COMMS.md §1)                                     #
# ---------------------------------------------------------------------- #
# The vehicle (SROT board) is sysid 1 / compid 1; commands target it. We
# present as the onboard computer, 255/191 (below). The companion MUST beat a
# >=1 Hz HEARTBEAT or the board trips its GCS failsafe and surfaces.
# (JETSON_COMMS.md is the firmware repo's filename for this contract; the name
# predates the Pi.)
VEHICLE_SYSID   = 1
VEHICLE_COMPID  = 1        # MAV_COMP_ID_AUTOPILOT1
SOURCE_SYSID    = 255
# 191 = MAV_COMP_ID_ONBOARD_COMPUTER. NOT pymavlink's default 190
# (MAV_COMP_ID_MISSIONPLANNER), and the difference is a failsafe, not cosmetics.
#
# The board's LoRa bridge synthesises its filler heartbeat as 255/190 -- byte-identical
# to what we used to send -- so the firmware could not distinguish the companion from
# the ground station. That makes a source-specific GCS failsafe impossible to write:
# a parameter naming "the companion" as 255/190 also matches the bridge, so a DEAD
# COMPANION with Bondor still connected holds the failsafe open and the vehicle station-keeps
# when it should surface. The firmware team declined to ship a fake fix for this
# (their JETSON_FEEDBACK §4) and asked us to take a distinct id. This is that.
#
# Ordering is safe in both directions -- deliberately, so neither repo has to wait:
# the board counts ANY heartbeat whose id is not its own
# (`msg.compid != MAV_COMPONENT_ID || msg.sysid != MAV_SYSTEM_ID`,
# fw mav_commands.cpp:687), so 191 feeds the current failsafe exactly as 190 did.
#
# FS_GCS_SYSID / FS_GCS_COMPID HAVE LANDED (fw params.cpp:148-149) with defaults
# 255 / 191 -- exactly SOURCE_SYSID / SOURCE_COMPID below. That is now a LIVE
# COUPLING, not a future plan: if either side moves, the board's source-scoped GCS
# failsafe stops recognising us and it SURFACES mid-mission, looking for all the
# world like a link fault. test_srot_protocol_drift pins both against params.cpp.
#
# Applied in auv_manager_node._setup_mavlink, before the link opens.
SOURCE_COMPID   = 191
GCS_FAILSAFE_MS = 5000     # board surfaces after this much HEARTBEAT silence
BAUD            = 115200   # ESP32 UART0, the vehicle build; direct-serial path

# ---------------------------------------------------------------------- #
#  Command ids (JETSON_COMMS.md §5, §10)                                  #
# ---------------------------------------------------------------------- #
# COMMAND_ACK.result values (MAVLink MAV_RESULT). Pinned here because older
# pymavlink dialects ship without CANCELLED=6, and these are the SROT move
# contract (JETSON_COMMS.md §5). IN_PROGRESS is the only non-terminal one.
ACK_ACCEPTED    = 0
ACK_DENIED      = 2
ACK_FAILED      = 4
ACK_IN_PROGRESS = 5
ACK_CANCELLED   = 6
# TEMPORARILY_REJECTED is the FIFTH dispatch outcome and is NOT in the four-result
# table JETSON_COMMS.md §5 documents -- but the firmware returns it whenever it
# misses a state mutex at dispatch: SROT_MOVE (mav_commands.cpp:329), accel-cal
# (:418) and DO_SET_SERVO (:464) on the payload path. The command never ran, so it
# is terminal for us: treating it as non-terminal means waiting out the whole
# deadline and reporting a bogus TIMEOUT for a move that was simply refused.
# Retrying is the caller's call, not this layer's.
#
# FIXED 2026-08-03: this was 3, which is MAV_RESULT_UNSUPPORTED, not
# TEMPORARILY_REJECTED. Verified against the firmware's own vendored enum,
# `lib/mavlink/common/common.h:1151` -> TEMPORARILY_REJECTED=1. The old value
# broke the move path in BOTH directions and neither was visible in a log:
#   * a real mutex miss (wire 1) was not in TERMINAL_ACKS, so `_relay_move_ack`
#     polled until the budget expired and reported a bogus TIMEOUT + braked --
#     exactly the failure the paragraph above says it prevents; and
#   * a genuine UNSUPPORTED (wire 3, what the board answers for a command it does
#     not implement) was reported as "board busy -- safe to retry", which is the
#     worst possible advice for a command that will never be supported.
# `test_srot_protocol_drift` now pins every one of these against common.h.
ACK_TEMPORARILY_REJECTED = 1
ACK_UNSUPPORTED = 3        # command not implemented by this firmware -- never retry
TERMINAL_ACKS   = frozenset({ACK_ACCEPTED, ACK_DENIED, ACK_FAILED, ACK_CANCELLED,
                             ACK_TEMPORARILY_REJECTED, ACK_UNSUPPORTED})

ACK_NAMES = {ACK_ACCEPTED: 'ACCEPTED', ACK_TEMPORARILY_REJECTED: 'TEMPORARILY_REJECTED',
             ACK_DENIED: 'DENIED', ACK_UNSUPPORTED: 'UNSUPPORTED', ACK_FAILED: 'FAILED',
             ACK_IN_PROGRESS: 'IN_PROGRESS', ACK_CANCELLED: 'CANCELLED'}

MOVE_DETAIL_TIMED_OUT = 1
MOVE_DETAIL_NOT_STARTED = 2
MOVE_DETAIL_VELOCITY_LOST = 3
MOVE_DETAIL_REACHED = 4

# Request token (srot-control-board#119, firmware include/config.h). SROT_MOVE
# param6 carries a whole number 1..MOVE_TOKEN_MAX, and every COMMAND_ACK for
# that request returns it in result_param2 above the detail byte, in the same
# frame. A board that does this says so with MOVE_CAP bit 0; one that does not
# ignores param6 and replies with the bare detail.
MOVE_DETAIL_MASK = 0xFF
MOVE_TOKEN_SHIFT = 8
MOVE_TOKEN_MAX = 0x7FFFFF
MOVE_CAP_TOKEN = 1


def move_ack_token(result_param2) -> int:
    """The request token in a SROT_MOVE ACK's result_param2; 0 when it has none."""
    try:
        value = int(result_param2)
    except (TypeError, ValueError):
        return 0
    return value >> MOVE_TOKEN_SHIFT if value > 0 else 0


def move_ack_detail(result_param2) -> int:
    """The MOVE_DETAIL_* in a SROT_MOVE ACK's result_param2, with or without a token."""
    try:
        value = int(result_param2)
    except (TypeError, ValueError):
        return 0
    return value & MOVE_DETAIL_MASK if value > 0 else 0
MAV_SEVERITY_WARNING = 4

CMD_SROT_MOVE = 31000      # the one custom verb; rides inside a COMMAND_LONG
CMD_DO_SET_SERVO = 183     # PCA9685 servo channel -> µs (payload release servo)
CMD_DO_SET_RELAY = 181     # PCA9685 MOSFET/switch channel on/off (payload solenoid)
CMD_USER_1    = 31010      # yaw spin (stunt)   -- no verb sends it; style_roll uses CMD_USER_3
CMD_USER_2    = 31011      # pitch spin (stunt)
CMD_USER_3    = 31012      # roll spin (stunt)
CMD_USER_4    = 31013      # pattern
CMD_USER_5    = 31014      # autotune start

# MAV_CMD_SROT_FLARE_ORDER -- an ordered colour sequence latched in the board's RAM
# (fw src/comms/flare_order.h). The operator sends it through the LoRa ground station
# during a run (SAUVC Task 4: the order is told to the team after Navigation). p1..p4 are
# colour codes per position, 0 ends the sequence; p7 is a nonce. The board reports the
# latch back as NAMED_VALUE_FLOAT FLARE_ORD (packed digits, position 1 most significant),
# FLARE_NON and FLARE_AGE, and publishes nothing named FLARE_* until an order arrives.
CMD_SROT_FLARE_ORDER = 31020
FLARE_MAX_SLOTS = 4
# The ONE colour table. The board stores digits only, so adding a colour is host-only.
FLARE_COLOURS = {'red': 1, 'blue': 2, 'yellow': 3, 'green': 4, 'orange': 5,
                 'white': 6, 'black': 7, 'purple': 8, 'pink': 9}
FLARE_LETTERS = {'R': 'red', 'B': 'blue', 'Y': 'yellow', 'G': 'green',
                 'O': 'orange', 'W': 'white'}


def flare_order_params(colours, nonce: int) -> list:
    """COMMAND_LONG params for an order; raises ValueError on anything the board refuses.

    Mirrors fw flare_order::pack(): 1..FLARE_MAX_SLOTS known colours, no repeats (a
    repeat is an operator typo, never a real order), nonce an integer in 0..65535.
    """
    names = [str(c).strip().lower() for c in colours]
    if not 1 <= len(names) <= FLARE_MAX_SLOTS:
        raise ValueError(f'an order has 1..{FLARE_MAX_SLOTS} colours, got {len(names)}')
    unknown = [n for n in names if n not in FLARE_COLOURS]
    if unknown:
        raise ValueError(f'unknown colour(s) {unknown}; known: {sorted(FLARE_COLOURS)}')
    if len(set(names)) != len(names):
        raise ValueError(f'repeated colour in {names}')
    if not (isinstance(nonce, int) and 0 <= nonce <= 65535):
        raise ValueError(f'nonce must be an int in 0..65535, got {nonce!r}')
    codes = [float(FLARE_COLOURS[n]) for n in names]
    return codes + [0.0] * (FLARE_MAX_SLOTS - len(codes)) + [0.0, 0.0, float(nonce)]


def flare_order_from_digits(value):
    """FLARE_ORD's packed digits -> tuple of colour names, or None if it is not an order."""
    if value is None or value != value or value <= 0 or value != int(value):
        return None
    by_code = {code: name for name, code in FLARE_COLOURS.items()}
    digits = str(int(value))
    if len(digits) > FLARE_MAX_SLOTS or len(set(digits)) != len(digits):
        return None
    try:
        return tuple(by_code[int(d)] for d in digits)
    except KeyError:
        return None


def parse_flare_order(text: str) -> tuple:
    """Operator text -> colour names. Accepts 'R-B-Y', 'RBY', 'red,blue,yellow'."""
    tokens = [t for t in re.split(r'[\s,\-/>]+', text.strip()) if t]
    if len(tokens) == 1 and len(tokens[0]) > 1 and tokens[0].isupper():
        tokens = list(tokens[0])
    out = []
    for t in tokens:
        name = FLARE_LETTERS.get(t.upper()) if len(t) == 1 else t.lower()
        if name is None:
            raise ValueError(f'unknown colour letter {t!r}; letters: {FLARE_LETTERS}')
        out.append(name)
    return tuple(out)

# MAV_CMD_DO_MOTOR_TEST -- fully implemented on the board and unused by us until
# now. Standard ArduPilot semantics: p1 = motor (1-BASED), p2 = throttle type
# (0 = percent, 1 = raw PWM us, 2 = pilot -> DENIED), p3 = throttle, p4 = the
# keep-alive window in SECONDS.
#
# THREE PRECONDITIONS, all enforced by the firmware and all worth knowing before
# calling it (mav_commands.cpp:366-402):
#   * motors must be armed. Disarmed returns MAV_RESULT_FAILED with
#     "Arm motors before testing motors."
#   * it is a keep-alive, not a one-shot. The board expires the test when the
#     resends stop -- and expiry AUTO-DISARMS. That is by design, so "the vehicle disarmed when I let go" is
#     the feature, not a fault.
#   * the window is clamped to 600..3000 ms whatever p4 says, and p4 = 0 gives
#     600. Bondor asks for 1 s and refreshes every 300 ms.
CMD_DO_MOTOR_TEST = 209
MOTOR_TEST_THROTTLE_PERCENT = 0
MOTOR_TEST_THROTTLE_PWM     = 1
MOTOR_TEST_WINDOW_MIN_MS = 600     # the firmware's floor; a 0 or absent p4 lands here
MOTOR_TEST_WINDOW_MAX_MS = 3000    # ...and its ceiling
MOTOR_TEST_KEEPALIVE_HZ  = 3.3     # 300 ms, Bondor's cadence: >= 2 Hz with margin

# ---------------------------------------------------------------------- #
#  SROT_MOVE p1 -- WIRE type codes (JETSON_COMMS.md §5 p1 table)          #
# ---------------------------------------------------------------------- #
# NOTE: these are the 0-based WIRE codes sent in p1. The firmware stores
# movement::Type = p1 + 1 and reports THAT internal enum in MV_TYPE (so a
# `forward` p1=0 reads back as MV_TYPE=1). Any p1 outside 0..9 -> DENIED.
MOVE_FORWARD  = 0   # p2=duration_s   p3=speed 0..1
MOVE_BACK     = 1   # p2=duration_s   p3=speed 0..1
MOVE_STRAFE_L = 2   # p2=duration_s   p3=speed 0..1
MOVE_STRAFE_R = 3   # p2=duration_s   p3=speed 0..1
MOVE_TURN     = 4   # p2=degrees      p3=yaw rate deg/s (0->MOVE_YAW_RATE)  p4=0 rel/1 abs
MOVE_DIVE     = 5   # p2=depth_m (>=0) p3=ignored (rate=MOVE_DEPTH_RATE)
MOVE_STOP     = 6   # brake to a halt
MOVE_HOLD     = 7   # p2=seconds (0=until timeout); station-keep (0 translation, hold depth+heading)
MOVE_STYLE    = 8   # p2=count of 360 rolls (always ROLL at 90 deg/s)
MOVE_ARC      = 9   # p2=duration_s   p3=fwd speed 0..1   p4=signed yaw rate deg/s
# Measured distance. Only a firmware built with SROT_DISTANCE_CONTROL accepts it
# (srot-control-board#110); stock DENIES it, so it is not in VALID_MOVE_TYPES. It
# is named here because movement::Type has it and MV_TYPE can report it.
MOVE_DIST     = 10
DIST_MAX_M = 20.0
DIST_MAX_SPEED_MPS = 0.5
DIST_MAX_TIMEOUT_S = 300.0
DIST_MAX_CURVE_DPS = 45.0          # turn * speed / metres, on a leg that turns
# The board says it ingests companion velocity with NAMED_VALUE_FLOAT DIST_CAP,
# once a second (mav_stream.cpp). Three missed announcements and it is not known.
VELOCITY_INGEST_NAME = 'DIST_CAP'
VELOCITY_INGEST_MAX_AGE_S = 3.0
# What the board did with each velocity sample: NAMED_VALUE_INT VEL_OK and VEL_REJ,
# running counts since boot, at most 5 Hz once it has seen one (task_mavlink.cpp
# reportBenchVelocity). Host 'sent' is ours; these are the board's 'accepted'.
VEL_ACCEPTED_NAME = 'VEL_OK'
VEL_REJECTED_NAME = 'VEL_REJ'
# Accepted by the receiver is not delivered to control (srot #230): VEL_DLV counts
# samples control took, VEL_RPL samples a newer one replaced before it did. Same
# report, same NAMED_VALUE_INT; absent on boards before #230.
VEL_DELIVERED_NAME = 'VEL_DLV'
VEL_REPLACED_NAME = 'VEL_RPL'
# The receiver's record (srot #234), DEBUG_FLOAT_ARRAY at 1 Hz once a sample was
# seen: format, accepted, delivered, replaced, the rejections by cause, the last
# accepted sample's receive age (ms) and its capture stamp in two 24-bit halves.
VEL_RECORD_NAME = 'VEL_REC'
VEL_RECORD_FORMAT = 1
VEL_REJECT_CAUSES = ('wrong source', 'not newer', 'future', 'expired', 'invalid')
VEL_RECORD_MAX_AGE_S = 3.0      # three records
# The least variance the board's velocity estimator accepts for one camera
# sample, (m/s)^2 (VelocityEstimator::Config::sample_var_floor): a 1 cm/s sigma.
# The host inflates its overlapping samples from this, not from a smaller value
# the board would clamp anyway.
VEL_SAMPLE_VAR_FLOOR = 1e-4
VEL_COUNT_MAX_AGE_S = 1.0      # five reports; a quiet counter is not a working one
# The board's own velocity model (srot-control-board rev 21, control/dead_reckoning.h):
# thrust from measured RPM through the frame, learnt from the downward camera, carried
# by drag through a camera gap. DEBUG_VECT VM_V at 10 Hz: x, y the body velocity
# (forward, starboard, m/s), z the larger axis sigma, time_usec the board time it is
# about. VM_STAT in the named batch, packed as below.
BOARD_VELOCITY_NAME = 'VM_V'
BOARD_VELOCITY_STATUS_NAME = 'VM_STAT'
# The current the model estimates (srot #232): DEBUG_VECT VM_C, x, y body m/s^2,
# z its sigma, time_usec equal to the VM_V it belongs to. Absent until a fit
# predicts; a VM_C on another board time is not this velocity's.
BOARD_CURRENT_NAME = 'VM_C'
# Which point a flow hold holds (srot #225, measured-distance builds), 10 Hz while
# POS_HOLD or a HOLD move on flow runs. DEBUG_VECT PH_V: x the anchor ID (one per
# origin), y the reacquisitions (origins taken after a loss), z the displacement
# sigma (m), time_usec the last camera capture the hold took (board us).
# NAMED_VALUE_FLOAT PH_STAT: kind + 4 * state + 16 * loss.
HOLD_REPORT_NAME = 'PH_V'
HOLD_STATUS_NAME = 'PH_STAT'
# The same report as one message (srot #227, hold_record.h), sent beside the pair:
# DEBUG_FLOAT_ARRAY, 10 Hz, and once with kind 0 when the hold stops. The pair arrives
# in two halves, so its first report has no state yet; a board that sends this is
# read from this alone. Fields: format, session, invocation, anchor, reacquisitions,
# kind, state, loss, sigma (m), capture age (s, -1 none), evidence, capture (two halves).
HOLD_RECORD_NAME = 'PH_REC'
HOLD_RECORD_FORMAT = 1
HOLD_RECORD_FIELDS = 13
HOLD_EVIDENCE = ('unavailable', 'observed', 'predicted')
HOLD_REPORT_MAX_AGE_S = 0.5
# 'move': a dive or a turn staying over its point (the board's MOVE_HOLD_XY).
HOLD_KINDS = ('none', 'pos_hold', 'hold_move', 'move')
HOLD_STATES = ('braking', 'holding', 'pilot', 'no_flow')
HOLD_LOSSES = ('none', 'pose', 'heading', 'camera_gap', 'uncertainty', 'controller', 'tilt')
BOARD_VELOCITY_MAX_AGE_S = 0.3        # three samples
# 'coast' (rev 22): nothing pushes the axis and no thrust model is learnt; drag
# can only slow the hull, so the board holds the velocity with a growing sigma.
BOARD_VELOCITY_SOURCES = ('none', 'camera', 'rpm', 'demand', 'coast')
# VM_STAT = source_x + BOARD_VELOCITY_SOURCE_BASE * source_y
#           + BOARD_VELOCITY_SOURCE_BASE ** 2 * flags (rev 22; rev 21 packed by 4).
BOARD_VELOCITY_SOURCE_BASE = 8
VM_FLAG_RPM_KNOWN_X = 1
VM_FLAG_RPM_KNOWN_Y = 2
VM_FLAG_DEMAND_KNOWN_X = 4
VM_FLAG_DEMAND_KNOWN_Y = 8
VM_FLAG_REVERSED = 16
VM_FLAG_RPM_INPUT = 32
VM_FLAG_CARRIED = 64                  # a learnt model, or a coast, carries both axes now
# A board built with the fused distance leg (srot-control-board#132) runs its
# own estimator on its own IMU, and says so with FLOW_CAP. It then takes message
# 103 only from the camera component: the camera's own measurement, never our
# filter's output, which coasts on the same IMU the board already has.
# MANUAL_CONTROL's extension axes. A board that reads them says which, once a
# second, with NAMED_VALUE_FLOAT MC_EXT (srot-control-board#126, manual_axes.h):
# bit 0 = s is pitch, bit 1 = t is roll. A board that does not say so drops both
# without a word, so nothing is sent on them until it is heard.
MANUAL_EXT_NAME = 'MC_EXT'
# Whose sticks the board is taking: system id * 256 + component id, NaN when
# nobody's. The first sender keeps them until it has been quiet for a second,
# and every other sender's MANUAL_CONTROL is dropped (fw onManualControl).
# Sent at 2 Hz, so a report older than three periods says nothing.
PILOT_SRC_NAME = 'PILOT_SRC'
# The kill state the board's control loop acts on (srot #219), sent whatever the power
# board's link: KILL goes silent with ESP-NOW about 15 cm down, KILL_ST does not
# (firmware control/power_witness.h; test_srot_protocol_drift holds these to it).
KILL_ST_NAME = 'KILL_ST'
KILL_INH_NAME = 'KILL_INH'
KILL_ST_CLEAR, KILL_ST_CUT, KILL_ST_UNKNOWN, KILL_ST_WITNESSED = 0, 1, 2, 3
PILOT_SRC_FRESH_S = 1.5
MC_EXT_PITCH = 0x01
MC_EXT_ROLL = 0x02
FLOW_INGEST_NAME = 'FLOW_CAP'
FLOW_SOURCE_COMPID = 100          # MAV_COMP_ID_CAMERA
# The board ends a leg when its newest capture is this old, so an older sample
# is not worth the link. A sample stamped ahead of now is a clock fault.
FLOW_MAX_AGE_S = 0.4
FLOW_MAX_AHEAD_S = 0.05
# The oldest sample worth sending. The board applies each at its capture instant and
# waits by itself for one under 250 ms before it settles; on its own hold code, samples
# steadily 350 ms old hold a point within 14 cm in a current and 380 ms lose it
# (measured-bars 147). A lower limit here ended legs the board would have flown.
FLOW_CONTROL_MAX_AGE_S = 0.35

# Absolute vs relative for MOVE_TURN p4. Absolute needs MAG_YAW_REF=1 on the board.
TURN_RELATIVE = 0
TURN_ABSOLUTE = 1

VALID_MOVE_TYPES = frozenset(range(0, 10))   # p1 0..9; anything else the board DENIEs

# MV_TYPE reports movement::Type, which is the wire p1 + 1 (see above).
MV_TYPE_NAMES = {
    MOVE_FORWARD + 1: 'forward', MOVE_BACK + 1: 'back', MOVE_STRAFE_L + 1: 'strafe_left',
    MOVE_STRAFE_R + 1: 'strafe_right', MOVE_TURN + 1: 'turn', MOVE_DIVE + 1: 'dive',
    MOVE_STOP + 1: 'stop', MOVE_HOLD + 1: 'hold', MOVE_STYLE + 1: 'style',
    MOVE_ARC + 1: 'arc', MOVE_DIST + 1: 'distance',
}
# The board streams MV_STATE / MV_TYPE / MV_PROG every 300 ms while a move runs
# (mav_stream.cpp, the move tracker) and stops when it ends, so a report older
# than three of those ticks is not the phase now (#615).
MOVE_REPORT_MAX_AGE_S = 1.0

# What the board can do, in one place (#611). An ACK, an advertised capability
# bit or a stored item is not execution: `MAV_PROTOCOL_CAPABILITY_MISSION_INT`
# is set and mission upload is ACCEPTED, but nothing on the board reads a stored
# item back. Mission sequencing runs on the companion. `connect` prints this
# table; test_srot_protocol_drift.py checks each row against the firmware source.
SUPPORT_STATES = ('stock', 'stock_not_exposed', 'storage_only', 'experimental',
                  'unavailable')
BOARD_SUPPORT = {
    # name: (state, firmware source, what it means for an operator)
    'srot_move': ('stock', 'mav_commands.cpp MAV_CMD_SROT_MOVE',
                  'wire types 0..9, run and braked on the board'),
    'manual_control': ('stock', 'mav_commands.cpp onManualControl',
                       'pilot stick; neutral after 1 s without a frame'),
    'set_mode': ('stock', 'mav_commands.cpp MAV_CMD_DO_SET_MODE',
                 'accepted is not taken: re-read HEARTBEAT'),
    'motor_test': ('stock', 'mav_commands.cpp MAV_CMD_DO_MOTOR_TEST', 'armed only'),
    'axis_stunt': ('stock_not_exposed', 'mav_commands.cpp MAV_CMD_USER_1..3',
                   'N x 360 on one axis; no Arati verb (#612)'),
    'fixed_pattern': ('stock_not_exposed', 'mav_commands.cpp MAV_CMD_USER_4',
                      'one built-in pattern, not an arbitrary route (#612)'),
    'mission_storage': ('storage_only', 'mission.cpp',
                        'upload, download and clear of an item array only'),
    'mission_execution': ('unavailable', 'mission.cpp (no reader)',
                          'the board never flies a stored route'),
    'measured_distance': ('experimental', 'srot-control-board#110 (wire type 10)',
                          'stock firmware DENIES it; separate build profile'),
    'move_request_token': ('stock', 'srot-control-board#119 (SROT_MOVE param6)',
                           'every move carries one; a board flashed before it says no '
                           'MOVE_CAP and ignores it'),
    'velocity_uplink': ('experimental', 'srot-control-board#108',
                        'sent by default; only a distance-control build ingests it '
                        'and says so with DIST_CAP, stock drops it'),
    'manual_pitch_roll': ('stock', 'srot-control-board#126 (MANUAL_CONTROL s, t)',
                          'drive sends pitch and roll only to a board that says MC_EXT; '
                          'a board flashed before it holds both level'),
    'flow_uplink': ('experimental', 'srot-control-board#132 (esp32-arati7-fused-distance)',
                    'the camera flow itself, sent as the camera component, only to a '
                    'fused-distance build that says FLOW_CAP'),
}

# ---------------------------------------------------------------------- #
#  Flight modes -- HEARTBEAT.custom_mode (JETSON_COMMS.md §3)             #
# ---------------------------------------------------------------------- #
MODE_STABILIZE   = 0
MODE_ACRO        = 1
MODE_DEPTH_HOLD  = 2
MODE_SURFACE     = 9
MODE_POS_HOLD    = 16   # ground stations' position-hold number: DEPTH_HOLD + the point on flow
MODE_MANUAL      = 19
MODE_MOTOR_DETECT = 20
MODE_AUTOTUNE    = 21
MODE_MOTOR_TUNE  = 22
MODE_AUTO        = 23   # the mode SROT_MOVE runs in (auto-entered on a move)
# Command-only modes: DO_SET_MODE cannot select these, but HEARTBEAT.custom_mode
# CAN carry them, so they must still map. A mission never commands them; seeing one
# mid-run means something else put the board there (see MODE_NAMES).
MODE_STUNT       = 100  # N x 360 spin on one axis (CMD_USER_1/2/3)
MODE_PATTERN     = 101  # multi-step pattern (CMD_USER_4)

# custom_mode int -> name. AratiState.mode carries the name. `set_depth` does
# not enter DEPTH_HOLD: it is a SROT_MOVE, which runs in AUTO.
#
# This is the COMPLETE FlightMode enum (fw state_types.h:33-45), not a selection of
# the ones we drive. `custom_mode` can carry any of them, and an unmapped value
# surfaces on /arati/state as 'UNKNOWN(100)' -- which reads like a comms fault when
# it is actually a real, nameable mode. 20/22 spin motors and 100/101 move the hull,
# so a supervisor that cannot name them cannot react to them either.
MODE_NAMES = {
    MODE_STABILIZE:    'STABILIZE',
    MODE_ACRO:         'ACRO',
    MODE_DEPTH_HOLD:   'DEPTH_HOLD',
    MODE_SURFACE:      'SURFACE',
    MODE_POS_HOLD:     'POS_HOLD',
    MODE_MANUAL:       'MANUAL',
    MODE_MOTOR_DETECT: 'MOTOR_DETECT',
    MODE_AUTOTUNE:     'AUTOTUNE',
    MODE_MOTOR_TUNE:   'MOTOR_TUNE',
    MODE_AUTO:         'AUTO',
    MODE_STUNT:        'STUNT',
    MODE_PATTERN:      'PATTERN',
}
MODE_INTS = {name: num for num, name in MODE_NAMES.items()}

# POS_HOLD holds the point over the floor on the downward camera (srot #222, rev
# 23; measured-distance builds only, refused without fresh flow). GUIDED stays
# absent: there is no position target on the board, so it fails in `mode_int`,
# as do other autopilots' spellings, POSHOLD and ALT_HOLD.
POS_HOLD_MIN_BEHAVIOUR_REV = 23

# Modes the board reports but DO_SET_MODE cannot select -- they are entered by
# command only (DUBURI_WS_INTEGRATION.md §4.2 "Settable by DO_SET_MODE?").
#
# They are in MODE_NAMES because custom_mode carries them and telemetry must name
# them; they are excluded from mode_int() because a DO_SET_MODE to one would be
# accepted-and-ignored by the board, leaving set_mode() to burn its whole 8 s
# deadline and report the generic "mode stayed STABILIZE". Refusing up front says
# the true thing: the mode exists, this is not how you enter it.
MODE_NOT_SETTABLE = frozenset({MODE_STUNT, MODE_PATTERN})


def mode_name(custom_mode) -> str:
    """custom_mode int -> mode name, or 'UNKNOWN(<n>)' for an unmapped value."""
    try:
        return MODE_NAMES.get(int(custom_mode), f'UNKNOWN({int(custom_mode)})')
    except (TypeError, ValueError):
        return 'UNKNOWN'


def mode_int(name) -> int | None:
    """Mode name -> custom_mode int for a SETTABLE mode, else None (fail-loud upstream).

    Returns None for MODE_NOT_SETTABLE (STUNT/PATTERN): those are real modes that
    `mode_name` must still name, but DO_SET_MODE cannot enter them -- use the
    CMD_USER_* commands."""
    key = str(name).strip().upper()
    num = MODE_INTS.get(key)
    if num is None or num in MODE_NOT_SETTABLE:
        return None
    return num


# ---------------------------------------------------------------------- #
#  MV_STATE -- movement phase (JETSON_COMMS.md §6 NAMED_VALUE_FLOAT)      #
# ---------------------------------------------------------------------- #
# Mirrors the firmware's phase enum EXACTLY:
#   enum { PH_IDLE = 0, PH_CRUISE, PH_BRAKE, PH_TURN, PH_DIVE, PH_STYLE,
#          PH_HOLD, PH_DONE };                       (fw movement.cpp:12)
#
# 6 is HOLD and 7 is DONE. Both this file and JETSON_COMMS.md previously stopped
# at `6: done`, so a station-keeping HOLD leg was named 'done' while the vehicle was
# still holding -- and DONE itself fell through to the 'mv7' fallback. Corrected
# 2026-08-01 against the firmware source (fw changelog §6/§10).
#
# MV_STATE is a progress HINT either way: the terminal COMMAND_ACK is the only
# authority on completion, which is why this never surfaced as a stuck mission.
MV_IDLE   = 0
MV_CRUISE = 1
MV_BRAKE  = 2
MV_TURN   = 3
MV_DIVE   = 4
MV_STYLE  = 5
MV_HOLD   = 6
MV_DONE   = 7
MV_STATE_NAMES = {
    MV_IDLE: 'idle', MV_CRUISE: 'cruise', MV_BRAKE: 'brake', MV_TURN: 'turn',
    MV_DIVE: 'dive', MV_STYLE: 'style', MV_HOLD: 'hold', MV_DONE: 'done',
}


# ---------------------------------------------------------------------- #
#  MANUAL_CONTROL scaling (JETSON_COMMS.md §4, DUBURI_WS_INTEGRATION §4.1)#
# ---------------------------------------------------------------------- #
# x=forward, y=lateral(+starboard), r=yaw all in -1000..1000; z=heave in
# 0..1000 with 500=NEUTRAL and z>500 = UP/ascend. The board CLAMPS these at
# entry (out-of-range is silently truncated, not rejected), so we clamp too --
# a units bug should under-drive, never burst.
MC_AXIS_MAX = 1000    # x/y/r full-scale
MC_Z_MAX    = 1000    # z full-scale
MC_Z_NEUTRAL = 500    # z centre = hold depth


def _clamp(v: float, lo: float, hi: float) -> float:
    """Clamp to [lo, hi]. NaN passes THROUGH -- callers must handle it.

    DO NOT "fix" this by clamping NaN to `lo`. Comparisons against NaN are all
    False, so NaN does fall through both branches -- but `lo` is only the safe
    answer where lo happens to BE the neutral value. For `unit_to_mc` lo is
    -1.0, i.e. FULL REVERSE THRUST, and for `unit_to_mc_z` it is full descend.
    That fix was written and caught here during B35 precisely because a
    range check accepts -1000 happily. Each converter names its OWN neutral.
    """
    return lo if v < lo else hi if v > hi else v


def unit_to_mc(u: float) -> int:
    """-1..1 -> -1000..1000 for MANUAL_CONTROL x/y/r (clamped). NaN -> 0 (NEUTRAL).

    Neutral, not the clamp floor: -1000 is full reverse on this axis (B35)."""
    u = float(u)
    if u != u:                     # NaN
        return 0
    return int(round(_clamp(u, -1.0, 1.0) * MC_AXIS_MAX))


def unit_to_mc_z(u: float) -> int:
    """-1..1 (up positive) -> 0..1000 with 500 neutral for MANUAL_CONTROL z (clamped).

    +1 (full ascend) -> 1000, 0 (hold) -> 500, -1 (full descend) -> 0. Matches the
    board's convention that z>500 ascends (heave positive = UP).

    NaN -> MC_Z_NEUTRAL (500 = hold depth). NOT the clamp floor, which is full
    descend (B35)."""
    u = float(u)
    if u != u:                     # NaN
        return MC_Z_NEUTRAL
    return int(round(MC_Z_NEUTRAL + _clamp(u, -1.0, 1.0) * (MC_Z_MAX - MC_Z_NEUTRAL)))


# ---------------------------------------------------------------------- #
#  Movement param defaults (PARAMETERS.md / JETSON_COMMS.md §8)           #
# ---------------------------------------------------------------------- #
# For reference + host-side sanity clamps; the board owns the live values.
MOVE_CRUISE_MAX = 0.80    # clamps a move's p3 speed
MOVE_YAW_RATE   = 45.0    # deg/s default turn rate when p3=0
MOVE_DEPTH_RATE = 0.10    # m/s dive/ascend ramp (firmware DEF_MOVE_DEPTH_RATE)
GAIN_FOR_AUTONOMY = 1.0   # MANUAL_CONTROL is halved until GAIN=1.0 (boots at 0.5)

# Two firmware literals that are not parameters, so we carry copies and have
# asked for them to become readable (upstream ask N section 3). Both stand
# between a host yaw demand and a turning propeller:
#
#   attitude_control.cpp:87   fabsf(yaw_stick) > 0.02f   compared AFTER expo;
#                             below it the board holds heading, not a rate.
#   mixer.cpp:102             if (t < 0.005f) return neutral
#
# `SrotFC.check_yaw_authority` is what makes the pair actionable rather than
# merely recorded. `actuation_model.STABILIZE_YAW_STICK_GATE` is the same first
# number, and a test parses the firmware source so neither copy can drift.
STABILIZE_YAW_STICK_GATE = 0.02
MIXER_CENTRE_EPS = 0.005

# --- the LIVE pilot gain, and why setting the parameter cannot reach it ------
#
# Boards below PILOT_ONLY_GAIN_REV only; from it the gain is the pilot's alone.
#
# `JS_GAIN_DEFAULT` is only the POWER-ON value. The firmware keeps the live gain
# in `s_gain_live`, which lazily adopts the parameter "on first use"
# (mav_commands.cpp:218) -- and `mav_stream.cpp:850` reads `pilotGain()` in the
# telemetry loop to publish the GAIN channel. That loop runs from boot, so the
# latch has ALWAYS happened before a companion finishes connecting.
#
# So `set_default_gain()` cannot affect the session that calls it, by
# construction. Measured on the live board: after our startup writes
# JS_GAIN_DEFAULT = 1.0, every GAIN sample across a 44 s capture read 0.500.
# The firmware's own source records the cost of this trap -- "They lost a whole
# pool session to exactly this: a JS_GAIN_DEFAULT = 1.0 write that never
# persisted, leaving MANUAL_CONTROL at half authority with nothing to indicate
# it."
#
# The one in-session path the firmware offers is a joystick button function
# delivered in MANUAL_CONTROL.buttons, dispatched on the PRESS EDGE
# (`mc.buttons & ~s_prev_buttons`). Verified live: 0.5 -> 1.0 in five presses,
# the board announcing "Gain 60%" ... "Gain 100%" as it went.
# MAV_SYS_STATUS_SENSOR_LEAK, from their vendored common.h:139. The board sets
# `present` always, `enabled` from LEAK_EN, and `health` SET = dry / CLEAR = leak.
# --------------------------------------------------------------------------- #
#  LANDING_TARGET uplink: the class map and the timeout ladder                 #
# --------------------------------------------------------------------------- #
#
# APPEND-ONLY, and 0 is reserved. Same discipline as the firmware's
# `SROT_SERVO_FUNC_*` and `movement::Type`: these numbers cross a repo boundary
# by hand, so INSERTING a value silently renames every class after it. 0 must
# stay UNSPECIFIED so an unconfigured sender reads as "unassigned" rather than
# as whichever class happens to be first.
#
# Why this exists at all: our two senders disagreed. `auv_manager_node`'s uplink
# tick sent a hardcoded `target_num=0` while `tools/pool/srot_uplink_check.py` sent
# `d.class_id` -- the detector's own index, which is a property of whichever
# model happens to be loaded and means something different for every one. So
# the field was either meaningless or model-dependent, and neither is a wire
# contract. Proposed upstream in PR #2 (VISION_API §6, answering their Q5).
UPLINK_CLASS_UNSPECIFIED = 0
# LANDING_TARGET.z: which clock `time_usec` is on. 0.0 = host wall clock,
# advisory (VISION_API §1.2, the original contract). 1.0 = microseconds since
# BOARD boot, the frame's capture instant mapped through ClockMap, so the board
# can de-rotate the bearing by its own gyro. Proposed upstream; the board
# ignores z today, so sending it is harmless before the PR merges.
UPLINK_TIME_BOARD = 1.0
# VISION_SPEED_ESTIMATE.covariance[8]: vertical velocity variance. A downward
# camera cannot see vertical motion, so it is sent as unobserved (1e6 m^2/s^2)
# rather than as a confident zero that would fight the board's depth loop.
SPEED_Z_UNOBSERVED_VAR = 1.0e6

# VISION_POSITION_ESTIMATE.covariance is the upper triangle of the 6x6 over
# (x, y, z, roll, pitch, yaw), row-major, 21 entries. These are the diagonal
# slots; (0,1) is the x-y cross term. A mistake here swaps confidence between
# axes with no error anywhere, which is why they are named rather than inlined.
POS_COV_IDX = {'xx': 0, 'xy': 1, 'yy': 6, 'zz': 11, 'rr': 15, 'pp': 18, 'yawyaw': 20}
# A position that jumps further than this between two estimates is a RESET (a
# prop fix, a heading anchor), not motion at any speed the hull can reach at
# 10 Hz. MAVLink's reset_counter tells the board to drop its deltas across it.
POS_RESET_JUMP_M = 0.5
UPLINK_CLASSES = {
    'gate':       1,
    'flare':      2,
    'red_pipe':   3,   # slalom
    'bin':        4,
    'blood':      5,
    'fire':       6,
    'torpedo':    7,
    'hole':       8,
    'rescue':     9,
    'person':    10,
}
UPLINK_CLASS_MAX = 10   # bump when appending; never renumber


def uplink_class_num(name) -> int:
    """Class name -> frozen wire id. Unknown or empty -> 0 = UNSPECIFIED.

    Case-insensitive because the detector's labels and a mission's strings have
    drifted in case before. An unmapped class deliberately sends 0 rather than
    raising: the bearing is still correct and still useful, and refusing to
    uplink a target because nobody has assigned it a number yet would be a
    worse failure than an unlabelled one.
    """
    if not name:
        return UPLINK_CLASS_UNSPECIFIED
    return UPLINK_CLASSES.get(str(name).strip().lower(),
                              UPLINK_CLASS_UNSPECIFIED)


# The timeout ladder, a cross-repo contract in VISION_API.md, asserted here
# and by the tests. The ordering is the whole point: each rung must
# expire strictly before the next, so authority reaches zero BEFORE loss is
# declared -- which is what makes a detection dropout a glide rather than a
# lurch. One edit to any of these silently breaks that, and the symptom is a
# vehicle that jerks when a box flickers.
UPLINK_FRESHNESS_S   = 0.10   # a sample older than this is not "this frame"
UPLINK_COAST_S       = 0.40   # steer on the tracker's prediction up to here
UPLINK_LOST_GRACE_S  = 0.80   # authority ramps to zero across this
UPLINK_DECLARE_LOST_S = 1.00  # only now is the target gone
UPLINK_LADDER = (UPLINK_FRESHNESS_S, UPLINK_COAST_S,
                 UPLINK_LOST_GRACE_S, UPLINK_DECLARE_LOST_S)

SYS_STATUS_SENSOR_LEAK = 2

JS_FUNC_NONE      = 0
JS_FUNC_GAIN_INC  = 42
JS_FUNC_GAIN_DEC  = 43
GAIN_MIN          = 0.10   # mav_commands.cpp:38
GAIN_MAX          = 1.00
GAIN_STEP         = 0.10
BTN_FUNC_PARAM    = 'BTN{}_FUNCTION'    # BTN0..BTN15
N_BUTTONS         = 16

# What the board does to a translation demand AFTER the gain, which our control
# loop does not model:
#
#     demand = ((1 - PILOT_EXPO) * sp + PILOT_EXPO * sp**3) * PILOT_SPEED
#
# with DEF_PILOT_EXPO = 0.30 and DEF_PILOT_SPEED = 1.0 (config.h:537-538). So
# the SMALL-SIGNAL gain a vision loop actually sees is
# `GAIN * (1 - PILOT_EXPO)` -- 0.35 at boot, 0.70 even after the gain fix
# above. The expo exists so a human stick has fine resolution near centre; for
# a proportional controller it is an unmodelled 30 % droop exactly in the
# terminal-alignment regime, plus a cubic term that makes one kp wrong at both
# ends of the error range.
PILOT_EXPO_DEFAULT  = 0.30
PILOT_SPEED_DEFAULT = 1.0

# The arming guard's real threshold, in METRES of depth error at the surface.
#
# It used to be the 0.90 above, applied to DEPTH_OUT. Two things changed that:
# fw rev 8 suppresses DEPTH_OUT while the controller is not running (so the guard
# had nothing to read while disarmed, which is the only time it runs), and the
# replacement signal DEPTH_CMD is `clamp(DEPTH_P * (depth - 0.10))` -- a clamped
# OUTPUT, not an error. Comparing a clamped output against a fixed number silently
# means a different physical depth the moment anyone retunes DEPTH_P.
#
# So the guard divides back out: implied_err_m = DEPTH_CMD / DEPTH_P, compared
# against this. 0.30 m reproduces the old behaviour exactly at DEPTH_P = 3.0
# (3.0 * 0.30 = 0.90) and now survives a gain change. The 2026-08-02 phantom baro
# read -3..-6.7 m, i.e. 10x over.
DEPTH_ERR_ARM_LIMIT_M = 0.30

# fw `mav_stream.cpp`: DEPTH_CMD = depth::preview(s.depth, 0.10f), and preview() is
# `clamp(DEPTH_P * (meas - tgt))`. So the 0.10 m target is BAKED INTO the number and a
# perfectly-zeroed barometer sitting in air still reads -0.10 m of "error".
#
# That matters because the quantity this guard actually wants is HOW FAR THE BAROMETER
# Is from zero at the surface, not how far it is from the preview's target. Comparing
# the raw error against 0.30 m spends a third of the budget on a constant offset --
# measured on the vehicle 2026-08-07, a healthy board at +0.15 m of baro offset read
# -0.25 m and sat 0.05 m from a FAIL it did not deserve.
#
# Recovering the board's own depth is exact while unsaturated:
#     depth = DEPTH_CMD / DEPTH_P + DEPTH_PREVIEW_TARGET_M
DEPTH_PREVIEW_TARGET_M = 0.10

# ...but NOT while clamped, which is the case that matters most: at |DEPTH_CMD| = 1.0
# the true depth is somewhere beyond the clamp and the formula above would report a
# harmless -0.23 m. So saturation is its own refusal, checked FIRST. The 2026-08-02
# phantom baro pinned here.
DEPTH_CMD_SATURATED = 0.99

# Baro offset that earns a WARN rather than a refusal: real, worth a `calibrate_depth`,
# not dangerous. Below the FAIL limit by enough that a normal offset does not cry wolf --
# a guard that fires on a healthy vehicle is a guard that gets overridden by habit.
DEPTH_OFFSET_WARN_M = 0.20

# fw `DEF_DEPTH_P` (include/config.h). Fallback when the board never answered the
# param read, pinned by the drift test so it cannot rot. srot #175 set 2.0 from the
# bench depth scoring (measured-bars 15.6); water has not confirmed it.
#
# The direction of an error here matters. `check_depth_loop_settled` recovers the
# depth error as `DEPTH_CMD / depth_p`, so assuming a gain HIGHER than the board runs
# shrinks the recovered error and the arming guard fails OPEN. A board still on the
# old 0.5 read through this fallback would do that, so the board's own value is used
# whenever it answers.
DEPTH_P_DEFAULT = 1.2    # firmware DEF_DEPTH_P, the gain flown on 2026-12-15

# YAW_REF (NAMED_VALUE_FLOAT, fw rev 9) -- `yaw_ref::State`. ONLY 2 means the heading
# is absolute; anything else and ATTITUDE.yaw is relative to wherever the BNO booted,
# which makes an absolute MOVE_TURN (p4=1) turn to a meaningless number.
#
# Magacc is not a proxy for this and must not be used as one: the alignment is
# protected by the |B| band and the sample-agreement test, neither of which depends
# on the sensor's self-assessment, and with a stored calibration `need_acc` drops to
# 0 so accuracy stops correlating with the outcome entirely.
YAW_REF_IDLE          = 0
YAW_REF_SAMPLING      = 1
YAW_REF_LOCKED        = 2
YAW_REF_REFUSED_CAL   = 3
YAW_REF_REFUSED_FIELD = 4
YAW_REF_REFUSED_NOISE = 5
YAW_REF_NAMES = {
    0: 'IDLE (MAG_YAW_REF off, or nothing attempted)',
    1: 'SAMPLING (still collecting)',
    2: 'LOCKED (heading is absolute)',
    3: 'REFUSED_CAL (mag accuracy too low)',
    4: 'REFUSED_FIELD (field magnitude implausible -- hard iron nearby)',
    5: 'REFUSED_NOISE (samples disagreed -- vehicle moving, or interference)',
}

# ---------------------------------------------------------------------- #
#  Firmware behaviour revision -- the cross-repo coordination signal      #
# ---------------------------------------------------------------------- #
# The board bumps SROT_FW_BEHAVIOUR_REV (fw include/config.h) whenever it changes
# OBSERVABLE behaviour that we have written a workaround for. Assert on THIS, never
# on the shape of their C++.
#
# What each revision changed, and what it meant for this host, is in
# .claude/context/platform/firmware-revisions.md. Two of them matter every day:
# rev 10 corrected an inverted yaw sense (hence the floor below), and rev 7
# shipped FRAME_REVERSE, a parameter that is 1 on our hull.
FW_BEHAVIOUR_REV = 26

# From this revision the board scales a pilot's MANUAL_CONTROL by the live gain and
# takes ours (SOURCE_SYSID / SOURCE_COMPID) as sent (firmware manual_axes.h, gainFor).
# Below it every sender is scaled, and the host works around it.
PILOT_ONLY_GAIN_REV = 24

# The ESP32-to-Pico thruster link protocol the board arms with (firmware
# shared/thruster_link_proto.h TL_PROTOCOL_REV; rev 19-20 refuse to arm with any
# other: "Pico firmware update needed"). The Pico reports its own as PIC_PROTO.
PICO_PROTOCOL_REV = 3

# The minimum revision this host code assumes. Flashing older firmware than this
# re-opens the coasting MOVE_STOP with no host brake left to cover it.
#
# NOT raised to 7 despite FRAME_REVERSE, deliberately: its default is 0, so a stock rev-7
# board and a rev-6 board command identical axes and there is no host workaround to gate.
# The axis flip is a PARAM this hull sets, not a revision property -- gating it here would
# strand a working rev-2 board while still not catching a rev-7 board with FRAME_REVERSE
# left at 0. The check that would actually catch it is a param read, not a rev compare.
# RAISED 2 -> 10 (2026-09-03). Rev 10 corrected an INVERTED YAW SENSE: below it,
# STABILIZE and DEPTH_HOLD span the hull because turning right makes yaw decrease,
# while roll and pitch read correctly so nothing looks wrong. Any host loop that closes
# on yaw -- which is exactly what the vision path does -- diverges on a rev <= 9 board.
# That is worth refusing hardware for; the older reasoning below is kept because it is
# still the right question to ask of every future rev.
# RAISED 10 -> 15 by the paired runtime repair. Earlier boards can report a
# DIVE timeout as success and cannot provide correlated MOTOR_DETECT results;
# revision 15 also carries the board output-disable and power-fault corrections.
# The first revision whose ARC takes the yaw rate with its sign (srot #111). An
# earlier board turns the wrong way for one of the two signs, and nothing else
# on the wire tells the two apart (srot #134), so the verb is refused below it.
ARC_MIN_BEHAVIOUR_REV = 16
# The first revision that flies DIST with a turn (param7) as a curve. An earlier board
# ignores it and flies straight, so the leg is refused below it.
CURVE_MIN_BEHAVIOUR_REV = 26

# NOT raised 15 -> 16. What rev 16 changes for a move this host sends is the
# arc, which is gated on its own above, and a relative turn past 180 degrees,
# which a rev-15 board takes the short way to the same heading. Neither is worth
# refusing a working rev-15 board for.
# RAISED 15 -> 20 (2026-12-10). This host models frame 4 (`arati`) and its
# active-output mask, which exist from revision 20; rev 17 moved the PID
# integral into output units, so gains tuned on an older board do not carry;
# rev 18 names the battery roles this host reads. Below 20 the board flies a
# frame and gains this host does not describe.
FW_BEHAVIOUR_REV_REQUIRED = 20

# Where the board reports it: `AUTOPILOT_VERSION.middleware_sw_version`. The board has
# no middleware, so that field was zero and free; request the message with
# MAV_CMD_REQUEST_MESSAGE(148). `SrotFC.check_behaviour_rev()` reads it and REFUSES TO
# ARM below the requirement. Verified on hardware: the board answers 2.
#
# The drift test that checks this same number is NOT a substitute. It reads the firmware
# repo off disk and skips when that repo is not checked out beside the workspace -- i.e.
# it skips on the vehicle, the one place the answer matters. Grepping a sibling repo is a
# developer-workstation convenience; the wire is the contract.
#
# 0 means "firmware older than 2026-08-01" (that build never populated the field), NOT
# "unknown". Fail closed on 0.
MSG_ID_AUTOPILOT_VERSION = 148

# ESC_STATUS msgid, as an INTEGER LITERAL on purpose.
#
# `mavutil.mavlink.MAVLINK_MSG_ID_ESC_STATUS` does not exist: upstream removed the
# WIP messages 290/291 from `common`, so pymavlink has no symbol for it and naming
# it raises AttributeError at import. We still need the number, because it is the
# stream key the board rates its RPM output by -- one SET_MESSAGE_INTERVAL on 291
# paces ESC_STATUS *and* the ESC_TELEMETRY_1_TO_4/5_TO_8 pair we actually decode.
MSG_ID_ESC_STATUS = 291

# ---------------------------------------------------------------------- #
#  Two batteries -- the board sends BATTERY_STATUS twice, with different  #
#  instance ids, and they mean physically different things.               #
# ---------------------------------------------------------------------- #
# MEASURED on the vehicle 2026-08-02: both stream at 2 Hz. PM1 is the electronics
# pack read by the ESP32's own ADC; PM2 is the THRUSTER pack, which the flight
# controller cannot read directly -- it arrives over ESP-NOW from the 2nd board, so
# it is absent whenever that link is down or `PM2_SRC`/`ESPNOW_EN` are misconfigured.
#
# Mixing them up is not cosmetic: on this hull PM1 read 1.35 V (nothing is wired to
# GPIO36) while PM2 read 14.74 V. A consumer that samples pymavlink's single
# per-msgid slot alternates between the two.
BATTERY_ID_MAIN     = 0   # PM1, electronics rail -> AratiState.battery_voltage
BATTERY_ID_THRUSTER = 1   # PM2, thruster pack, via ESP-NOW

# NAMED_VALUE_FLOAT's `name` field is 10 CHARS and the board does not shorten its
# own strings -- so "BARO_HEALTH" arrives as "BARO_HEALT", truncated silently. Looking
# up the full name finds nothing and returns None, which is indistinguishable from
# "the board did not send it". This is the same 10-char trap that produced our worst
# misreading of this signal: BARO_HEALT was read as a health SCORE, so `3` looked
# excellent when it means NOT INITIALISED.
NAME_BARO_HEALTH = 'BARO_HEALT'
NAME_BARO_INIT = 'BARO_INIT'

# bar30.h:33. A fault CODE, not a score -- larger is worse, and 0 is the good one.
BARO_HEALTH_TEXT = {
    0: 'healthy',
    1: 'jitter (peak-to-peak over BARO_JIT_MAX)',
    2: 'read failures',
    3: 'not initialised',
}


def baro_health_text(value):
    """Human text for a BARO_HEALTH code. None/NaN -> 'not reported'.

    Never invents a reading: an unknown code is reported as unknown rather than
    mapped to the nearest known one.
    """
    if value is None:
        return 'not reported'
    try:
        if value != value:            # NaN
            return 'not reported'
        code = int(round(float(value)))
    except (TypeError, ValueError):
        return 'not reported'
    return BARO_HEALTH_TEXT.get(code, f'unknown code {code}')


# bar30::InitStatus (src/drivers/bar30.h). This describes start-up, while
# BARO_HEALT also covers faults after the first valid pressure sample.
_BARO_INIT_TEXT = {
    0: 'ready',
    1: 'awaiting pressure',
    2: 'reset I2C error',
    3: 'PROM I2C error',
    4: 'PROM short read',
    5: 'PROM CRC or contents invalid',
    6: 'no valid pressure',
}


def baro_init_text(value: float | None) -> str:
    """Decode the named wire value without rounding malformed enum values."""
    if value is None or not math.isfinite(value):
        return 'not reported'
    return _BARO_INIT_TEXT.get(value, f'unknown code {value:g}')


# ---------------------------------------------------------------------- #
#  LEAK: why we still read NAMED_VALUE_FLOAT and not SYS_STATUS           #
# ---------------------------------------------------------------------- #
# We asked the board to move LEAK onto the SYS_STATUS extended health bits, because
# NAMED_VALUE_FLOAT multiplexes MV_STATE/LEAK/WTEMP/GAIN onto one msgid and pymavlink caches
# exactly one message per msgid -- so whichever arrived last wins and leak REPORTING was
# probabilistic. The board did it (fw rev 3), and it is verified on the wire:
# present_extended = health_extended = 0x02.
#
# We still cannot read it, and this is the trap:
#
#   pymavlink 2.4.49's SYS_STATUS message has THIRTEEN fields and no extensions.
#   `MAVLink_sys_status_message.fieldnames` ends at `errors_count4`. The board sends 40
#   bytes; pymavlink parses the first 31 against its own schema and DISCARDS the rest.
#   `getattr(msg, 'onboard_control_sensors_health_extended', None)` is None. Always.
#
# Exactly the ESC_STATUS(291) failure wearing a different hat: the data is on the wire and
# our library cannot see it. So the firmware keeps sending NAMED_VALUE_FLOAT("LEAK") as a
# deprecated duplicate, and the real fix on OUR side is to stop reading LEAK out of
# pymavlink's single-slot cache -- see SrotFC._drain_named / telemetry().
#
# Flip this to True only after confirming `'onboard_control_sensors_health_extended' in
# mavutil.mavlink.MAVLink_sys_status_message.fieldnames` on the pymavlink you deploy.
SYS_STATUS_HAS_EXTENDED_HEALTH = False
MAV_SYS_STATUS_SENSOR_LEAK     = 0x02


def sanitize_speed(speed: float) -> float:
    """Clamp a 0..1 move speed to [0, MOVE_CRUISE_MAX] (the board clamps too).

    NaN FAILS SAFE TO ZERO. `_clamp` is written with comparisons, and every
    comparison against NaN is False, so a NaN fell straight through the clamp
    and onto the wire as p3 (B35). Zero is the fail-safe direction here: no
    motion. `inf` needs no special case -- it compares True and clamps.
    """
    speed = float(speed)
    if speed != speed:            # NaN: the one value that is not equal to itself
        return 0.0
    return _clamp(speed, 0.0, MOVE_CRUISE_MAX)


# ---------------------------------------------------------------------- #
#  Payload -- PCA9685 aux expander on the SROT board (config.h SECTION 5) #
# ---------------------------------------------------------------------- #
# The payload is integrated into SROT now (NO separate USB ESP32): a 16-channel
# PCA9685 servo/MOSFET expander on the board's I2C bus, driven over MAVLink.
#   * channels 0..7  = PCA_SERVO  (PWM µs, SERVO_MIN_US..SERVO_MAX_US) via DO_SET_SERVO
#     (DO_SET_SERVO p1 is 1-BASED, so PCA ch c -> p1 = c+1)
#   * channels 8..15 = PCA_SWITCH (MOSFET on/off) via DO_SET_RELAY
#     (DO_SET_RELAY p1 is a 0-based INSTANCE -> PCA ch = PCA_RELAY_BASE_CH + instance)
PCA9685_NUM_CH      = 16
SERVO_MIN_US        = 1000
SERVO_MAX_US        = 2000
PCA_PAYLOAD_SERVO_CH = 0    # config.h default payload-release servo (0-based)
PCA_RELAY_BASE_CH   = 8     # first MOSFET/switch channel (0-based)

# ---------------------------------------------------------------------- #
#  Channel ROLE -- the board owns it, we only read it                     #
# ---------------------------------------------------------------------- #
# Each PCA9685 channel's role is a FIRMWARE parameter, set in Bondor, exposed as
# `SERVO{n}_ROLE` where n = PCA channel + 1 (so SERVO9_ROLE is PCA channel 8).
#
# arati_ws drives SWITCH channels ONLY. The PWM/servo channels belong to the
# on-board manipulator arm, and firing one from a mission would move the arm during
# a drop. We therefore READ the role and refuse anything that is not a switch --
# rather than keeping a host-side copy of the wiring, which goes stale SILENTLY the
# moment a channel is re-roled on the board.
#
# The 1-8 / 9-16 split is a default, not the wiring. It is only the initial value
# of the per-channel param (`(c < 8) ? 1.0f : 2.0f`, fw params.cpp), freely re-rolled
# from Bondor. Nothing in this file or above it may assume it -- read the role. It is
# recorded here only because it is what this hull happened to read on 2026-08-02, and
# because stating it as folklore is how it got believed in the first place.
PCA_ROLE_PARAM_FMT  = 'SERVO{}_ROLE'
PCA_ROLE_DISABLED   = 0
PCA_ROLE_SERVO      = 1     # PWM -- the arm. arati_ws MUST NOT drive these.
PCA_ROLE_SWITCH     = 2     # MOSFET/relay HIGH-LOW -- the payload. Ours.
PCA_ROLE_NAMES      = {PCA_ROLE_DISABLED: 'DISABLED',
                       PCA_ROLE_SERVO:    'SERVO (PWM, on-board arm)',
                       PCA_ROLE_SWITCH:   'SWITCH (MOSFET/relay)'}
# A role-2 channel has no pulse width: the firmware reads DO_SET_SERVO's µs as a
# LEVEL for it (>= 1500 = ON), which makes every channel addressable by its own
# number whatever its role (fw mav_commands.cpp:471-479).
PCA_SWITCH_ON_US    = 2000
PCA_SWITCH_OFF_US   = 1000

# ---- SERVOn_FUNCTION -- WHAT is wired there, as opposed to HOW it is driven ---- #
#
# ROLE (above) is the AUTHORITY: it decides whether a channel may be actuated at all,
# and the firmware enforces it. FUNCTION is the IDENTITY: it decides what we CALL the
# channel. The two are orthogonal, and conflating them is the bug to avoid -- setting
# a FUNCTION never makes a channel fireable.
#
# The firmware deliberately does not read `servo_func` (grep over its src/ + include/
# returns only the declaration and the param-table row). It is storage, served by the
# ordinary param protocol, so the payload map lives ON THE BOARD and travels with the
# hull -- instead of in a host-side table that goes stale the moment someone re-wires
# a channel, whose failure mode is firing the manipulator arm during a drop.
#
# APPEND-ONLY. Canonical numbers are `SROT_SERVO_FUNC_*` in the firmware's
# include/config.h; Bondor mirrors them in src/shared/protocol.ts. Inserting a value
# silently renames every payload after it. test_srot_protocol_drift pins all three.
PCA_FUNC_PARAM_FMT  = 'SERVO{}_FUNCTION'
PCA_FUNC_NONE       = 0     # param default -- an unconfigured board reads "unassigned"
PCA_FUNC_TORPEDO    = 1
PCA_FUNC_DROPPER    = 2
PCA_FUNC_GRIPPER    = 3
PCA_FUNC_LIGHT      = 4
PCA_FUNC_CAMERA     = 5
PCA_FUNC_AUX        = 6
PCA_FUNC_NAMES      = {PCA_FUNC_NONE:    'unassigned',
                       PCA_FUNC_TORPEDO: 'torpedo',
                       PCA_FUNC_DROPPER: 'dropper',
                       PCA_FUNC_GRIPPER: 'gripper',
                       PCA_FUNC_LIGHT:   'light',
                       PCA_FUNC_CAMERA:  'camera',
                       PCA_FUNC_AUX:     'aux'}


# --------------------------------------------------------------------------- #
#  MOTOR_DETECT (mode 20) -- the GATE 0 procedure, run from here              #
# --------------------------------------------------------------------------- #
# The token an operator must hand `SrotFC.motor_detect()` to actually run it.
# A bool default would make an accidental run one keystroke away, and this
# routine PULSES ALL EIGHT THRUSTERS and then rewrites the direction signs the
# attitude controllers depend on.
MOTOR_DETECT_TOKEN = 'RUN MOTOR DETECT IN WATER'

# 8 motors x (500 ms settle + 500 ms thrust), plus however long the gyro takes
# to go quiet before each one. 60 s is generous; the refusal on timeout says
# what it saw rather than assuming failure.
MOTOR_DETECT_TIMEOUT_S = 60.0

# --------------------------------------------------------------------------- #
#  The safety gates: board params that SILENTLY disable behaviour               #
# --------------------------------------------------------------------------- #
# Twenty-one board parameters default to zero, and several of them gate safety
# behaviour rather than a convenience. A disabled gate is invisible: nothing
# errors, nothing logs, the feature simply never happens -- which is the exact
# defect class that has already cost this project a round three times (the
# vision verbs in SURFACE, the disarmed SROT_MOVE, MTUNE_EN).
#
# Each entry: (param, expected, severity, what it gates)
#   `expected` is what the value must be for the feature to be LIVE.
#   Severity 'CRIT' = a safety behaviour is off; 'WARN' = behaviour differs from
#   what a mission author would assume.
#
# This table is not a set of defaults to write. It is what to READ and report.
# Enabling a motor-spinning mode or a failsafe threshold is an operator decision
# on a specific hull, and a host that quietly set them would be worse than one
# that never looked.
SAFETY_GATES = (
    # LEAK_EN gates BOTH the leak failsafe and the leak pre-arm refusal
    # (fw arming.cpp:37). Measured 0 on this vehicle's board 2026-09-03: as
    # configured, a leak neither blocks arming nor surfaces the hull.
    ('LEAK_EN',       1.0, 'CRIT', 'leak failsafe AND the leak pre-arm refusal'),
    # ESPNOW_EN is -1 OFF / 0 AUTO / +1 ON. AUTO depends on PM sources;
    # espnow_requested resolves it instead of comparing it with this row's 1.
    # It gates the whole 2nd-board link: the THRUSTER pack voltage, the
    # kill-switch state, the mixer's voltage linearisation and the low-thruster-
    # battery failsafe all go dark together (fw second_board/main.cpp:29-31).
    ('ESPNOW_EN',     1.0, 'CRIT', '2nd-board link: thruster volts, kill state, '
                                   'mixer compensation, battery failsafe'),
    # ARMING_CHECK == 0 makes canArm() return true immediately
    # (fw arming.cpp:13-14) -- EVERY board-side pre-arm check is skipped,
    # including the leak and battery refusals above.
    ('ARMING_CHECK',  1.0, 'CRIT', 'ALL board-side pre-arm checks'),
    ('FS_BAT_ENABLE', 1.0, 'CRIT', 'low-thruster-battery failsafe'),
    # Lowered to 12.4 for one pool session (2026-12-14), and nothing would have
    # said so on the next dive. 13.2 is the firmware default.
    ('FS_BAT_VOLTAGE', 13.2, 'WARN', 'the low-thruster-battery failsafe acts '
                                     'later than its default'),
    ('FS_GCS_ENABLE', 1.0, 'CRIT', 'GCS-loss failsafe (host silence -> surface)'),
    # Two ceilings where 0 means off; a board without them answers nothing, which
    # is reported as unreadable. FS_DEPTH_MAX (srot #197): past it for 1 s, surface,
    # in any mode. FS_ESC_TEMP (srot #198, #201): the hottest ESC past it for 5 s
    # warns, repeated every 30 s, and surfaces only with FS_ESC_TEMP_ACT 1 (default 0,
    # the owner's choice: a hot ESC must not end a run). The ESC firmware's own thermal
    # cut is disabled, so this is the only watch on it; the port roll ESC reached
    # 83 deg C in ten armed minutes on 2026-12-15.
    ('FS_DEPTH_MAX',  None, 'CRIT', "the board's own depth floor"),
    ('FS_ESC_TEMP',   None, 'CRIT', 'ESC overheat warning'),
    # Not safety, but it changes how far a timed leg travels: without a pack
    # voltage the mixer cannot linearise thrust, so distance is battery-state
    # dependent. Needs ESPNOW_EN too -- the data has to arrive first.
    ('MOT_BAT_V_MAX', None, 'WARN', 'thrust linearisation (a timed leg is '
                                    'pack-state dependent without it)'),
    ('THR_TRIM_EN',   1.0, 'WARN', 'per-motor thrust normalisation from RPM'),
)


SAFETY_GATE_READ_PARAMS = tuple(row[0] for row in SAFETY_GATES) + ('PM1_SRC', 'PM2_SRC')


def espnow_requested(values):
    """Radio startup requested by configuration, not evidence of a live link."""
    v = values.get('ESPNOW_EN')
    if v is None or not math.isfinite(v):
        return None, 'ESPNOW_EN unreadable or non-finite'
    if v <= -0.5:
        return False, 'forced OFF'
    if v >= 0.5:
        return True, 'forced ON (link health still requires telemetry)'
    p1, p2 = values.get('PM1_SRC'), values.get('PM2_SRC')
    if p1 is None or p2 is None or not all(math.isfinite(p) for p in (p1, p2)):
        return None, 'AUTO unresolved: PM1_SRC/PM2_SRC unreadable'
    # Match the firmware's C++ cast to integer, including fractional inputs.
    p1, p2 = int(p1), int(p2)
    requested = p1 == 2 or p2 in (1, 2)
    return requested, ('AUTO requests radio from PM sources' if requested else
                       'AUTO idle: no PM source requests radio')


def safety_gate_findings(values):
    """[(severity, param, text)] for every gate that is OFF or UNREADABLE.

    Pure: takes {param: float|None} and returns findings, so the whole table is
    testable with no board attached. `None` means the parameter could not be
    read, which is reported as its own finding -- absence is not a pass.
    """
    out = []
    for name, expected, sev, gates in SAFETY_GATES:
        v = values.get(name)
        if name == 'ESPNOW_EN':
            requested, why = espnow_requested(values)
            if requested is not True:
                out.append((sev, name, f'{why} -- {gates}'))
        elif v is None or not math.isfinite(v):
            out.append((sev, name, f'UNREADABLE -- gates {gates}'))
        elif expected is None:                 # "must be set to something > 0"
            if v <= 0.0:
                out.append((sev, name, f'is 0 -- {gates}'))
        elif v < expected - 1e-6:
            # A switch below 1 is off; a threshold below its value still works.
            state = 'DISABLED' if expected == 1.0 else 'LOWERED'
            out.append((sev, name, f'is {v:g}, wanted {expected:g} -- '
                                   f'{state}: {gates}'))
    return out


# --------------------------------------------------------------------------- #
#  AUTOTUNE (21) and MOTOR_TUNE (22) -- the other two in-water procedures       #
# --------------------------------------------------------------------------- #
# Separate tokens, because these are NOT the same risk as MOTOR_DETECT. Detect
# pulses each thruster for 500 ms; AUTOTUNE runs a RELAY on the attitude loops
# for ~a minute at full authority and then REWRITES EVERY PID, and MOTOR_TUNE
# spins one motor at a time through a throttle ramp. A single shared token would
# let an operator who meant one reach the others.
AUTOTUNE_TOKEN   = 'RUN AUTOTUNE IN WATER'
MOTOR_TUNE_TOKEN = 'RUN MOTOR TUNE IN WATER'

# ~1 minute quoted by the firmware header (rate loops -> angle loops -> depth),
# doubled: the phases are terminated by limit-cycle CONSENSUS, not by a clock,
# so a marginal plant legitimately takes longer. The refusal on timeout reports
# what it saw.
AUTOTUNE_TIMEOUT_S   = 150.0
# 8 motors x (ramp + level holds + relay), and it averages across motors.
MOTOR_TUNE_TIMEOUT_S = 300.0

# MOTOR_TUNE is gated on a param that defaults to zero.
# `mt_active = (mode == MOTOR_TUNE) && (g_params.mtune_en > 0.5f) && armed`
# (fw task_control_loop.cpp:509), and `DEF_MTUNE_EN = 0.0f`
# (fw config.h:588). So SET_MODE alone enters the mode and the tuner never
# starts -- the mode sits there doing nothing, which is the silent-no-op shape
# that has already cost us a round (vision verbs in SURFACE).
MOTOR_TUNE_ENABLE_PARAM = 'MTUNE_EN'

# The PIDs AUTOTUNE rewrites, read before and after so the caller is told what
# actually moved rather than "finished".
AUTOTUNE_PID_PARAMS = (
    'RATE_RLL_P', 'RATE_RLL_I', 'RATE_RLL_D',
    'RATE_PIT_P', 'RATE_PIT_I', 'RATE_PIT_D',
    'RATE_YAW_P', 'RATE_YAW_I', 'RATE_YAW_D',
    'ANG_RLL_P',  'ANG_PIT_P',  'ANG_YAW_P',
    'DEPTH_P',    'DEPTH_I',    'DEPTH_D',
)

# What MOTOR_TUNE writes: the throttle->RPM plant fit, averaged across motors.
MOTOR_TUNE_PARAMS = ('RPM_KP', 'RPM_KI', 'FF_A', 'IDLE', 'MOT_SPIN_MIN')

# The per-motor sign MOTOR_DETECT writes. It MULTIPLIES with MOT_n_DIRECTION;
# neither display shows the product, which is exactly how the 2026-08-07
# confusion happened (fw mav_stream.cpp:457).
# A battery instance whose MEDIAN step between samples exceeds this is an
# unwired sense pin, not a battery. Measured on the vehicle 2026-09-22: the
# floating PM1 rail steps a median of 6.48 V per sample; a real pack sags about
# 1 V under load. The bar sits between them by a factor of three either way.
BATTERY_MAX_STEP_V = 2.0
BATTERY_STEP_WINDOW = 16        # samples kept for the median
BATTERY_STEP_MIN_SAMPLES = 8    # below this, do not accuse it
BATTERY_MAX_JUMPS = 3           # jumps past the bar in the window: a glitch makes 2
BATTERY_MIN_V = 3.0             # an empty lithium cell; no pack in service reads under it
BATTERY_MAX_LOWS = 2            # samples under BATTERY_MIN_V in the window: a glitch makes 1

CAL_MDIR_PARAMS = tuple(f'CAL_MDIR{i}' for i in range(1, 9))
MOT_DIRECTION_PARAMS = tuple(f'MOT_{i}_DIRECTION' for i in range(1, 9))

# CTRL_TRACE: the board's 20 Hz PID trace, DEBUG_FLOAT_ARRAY array_id 21315, streamed
# while the parameter CTRL_TRACE is 1 (firmware include/control_trace.h, schema 2).
# Read by tools/pool/srot_replay.py --review, the water-test review. Indices into data[].

# NAV_TIMING (srot #202): with CTRL_TRACE 1 the board sends its 5 s timing and health
# window packed, three DEBUG_FLOAT_ARRAY parts: data[0] schema, data[1] part, data[2..57]
# fields part*56 onwards. Field order is the firmware's docs/NAV_TIMING_FIELDS.txt, which
# test_srot_protocol_drift holds this tuple to. Counts are per window, not since boot.
NAV_TIMING_ARRAY_ID = 21316
NAV_TIMING_SCHEMA = 1
NAV_TIMING_PART_FIELDS = 56
NAV_TIMING_FIELDS = (
    'BNO_TXN', 'BNO_MAXUS', 'BNO_P99US', 'BNO_NACK', 'BNO_TO', 'BNO_DEF', 'BNO_CLR', 'ICM_TXN',
    'ICM_MAXUS', 'ICM_P99US', 'ICM_NACK', 'ICM_TO', 'ICM_DEF', 'ICM_CLR', 'BAR_TXN',
    'BAR_MAXUS', 'BAR_P99US', 'BAR_NACK', 'BAR_TO', 'BAR_DEF', 'BAR_CLR', 'SNS_N', 'SNS_OVR',
    'CTL_N', 'CTL_OVR', 'DSH_N', 'DSH_OVR', 'NAV_WIN', 'SNS_STEP', 'SNS_MS', 'CTL_IN_US',
    'CTL_PRE_US', 'CTL_PID_US', 'CTL_OUT_US', 'TX_LOW', 'TX_NAM_B', 'TX_OTH_B', 'TX_DROP',
    'TX_HB_DRP', 'REF_LOCK', 'REF_OLD', 'REF_HIST', 'REF_GRAV', 'REF_RATE', 'REF_ERR', 'REF_OK',
    'REF_P99US', 'REF_MAXUS', 'REF_GAPUS', 'PIC_ID_OK', 'PIC_ID_BAD', 'PIC_ID_CRC', 'PIC_TLM_N',
    'PIC_TL_CRC', 'PIC_RP_CRC', 'PIC_RESCAN', 'PIC_RX_OVF', 'PUB_N', 'PUB_GAPUS', 'IN_MAXUS',
    'PRE_MAXUS', 'PID_MAXUS', 'OUT_MAXUS', 'L01_US', 'L01_MISS', 'L02_US', 'L02_MISS', 'L03_US',
    'L03_MISS', 'L04_US', 'L04_MISS', 'L05_US', 'L05_MISS', 'L06_US', 'L06_MISS', 'L07_US',
    'L07_MISS', 'L08_US', 'L08_MISS', 'L09_US', 'L09_MISS', 'L10_US', 'L10_MISS', 'L11_US',
    'L11_MISS', 'L12_US', 'L12_MISS', 'L13_US', 'L13_MISS', 'L14_US', 'L14_MISS', 'L15_US',
    'L15_MISS', 'L16_US', 'L16_MISS', 'L17_US', 'L17_MISS', 'L18_US', 'L18_MISS', 'L19_US',
    'L19_MISS', 'L20_US', 'L20_MISS', 'L21_US', 'L21_MISS', 'L22_US', 'L22_MISS', 'L23_US',
    'L23_MISS', 'L24_US', 'L24_MISS', 'L25_US', 'L25_MISS', 'L26_US', 'L26_MISS', 'L27_US',
    'L27_MISS', 'L28_US', 'L28_MISS', 'L29_US', 'L29_MISS', 'L30_US', 'L30_MISS', 'L31_US',
    'L31_MISS', 'L32_US', 'L32_MISS', 'L33_US', 'L33_MISS', 'L34_US', 'L34_MISS', 'L35_US',
    'L35_MISS', 'CTL_SKIP', 'DSH_SKIP', 'A_ADM_N', 'A_ADM_US', 'A_ADM_MAX', 'A_MOV_N',
    'A_MOV_US', 'A_MOV_MAX', 'A_ATT_N', 'A_ATT_US', 'A_ATT_MAX', 'A_DEP_N', 'A_DEP_US',
    'A_DEP_MAX', 'A_MIX_N', 'A_MIX_US', 'A_MIX_MAX', 'A_N', 'A_ICM_N', 'A_SNS_N', 'A_DSH_N',
    'A_ALONE_N', 'A_ALONE_US', 'A_OTHER_US', 'A_MIN_US', 'A_CYCLES', 'CPU_MHZ', 'BAR_PUB_N',
    'BAR_GAP_MS', 'BAR_AGE_MS',
)



def nav_timing_part(data):
    """{field: value} for one NAV_TIMING part, or {} for an unknown schema."""
    if len(data) < 2 or int(data[0]) != NAV_TIMING_SCHEMA:
        return {}
    start = int(data[1]) * NAV_TIMING_PART_FIELDS
    return {NAV_TIMING_FIELDS[start + j]: data[2 + j]
            for j in range(min(NAV_TIMING_PART_FIELDS, len(data) - 2))
            if start + j < len(NAV_TIMING_FIELDS)}


CTRL_TRACE_ARRAY_ID = 21315
CTRL_TRACE_SCHEMA = 2
CTRL_TRACE_FIELDS = {
    'demand': (0, 8),          # per output: bidirectional DShot code, 0 = stopped
    'rate_target': (8, 11),    # rate controllers' setpoints, rad/s (roll, pitch, yaw)
    'depth_target': (11, 12),  # m, positive down
    'mask': (12, 13),          # outputs in use
    'schema': (13, 14),
    'gyro': (14, 17),          # rad/s
    'attitude': (17, 20),      # roll, pitch, yaw, rad
    'depth': (20, 21),         # m, positive down
    'angle_target': (21, 24),  # rad
    'output': (24, 27),        # attitude controllers' outputs, normalised torque
    'depth_output': (27, 28),  # normalised heave, positive ascends
}
