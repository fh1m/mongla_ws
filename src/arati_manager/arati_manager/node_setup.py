"""Bringing the node up: parameters, the board link, the recorder, the preflight reads.

Mixed into `AUVManagerNode` (auv_manager_node.py), which owns the board,
the publishers and the state these methods read.
"""
from __future__ import annotations

import collections
import math
import threading
import time

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from geometry_msgs.msg import Point, PointStamped

from arati_interfaces.msg import AratiState, HeadingAnchor

from arati_control import Arati
from arati_control.fc import packed_names
from arati_control.fc._srot_base import mavutil
from arati_control.fc.port_guard import PortGuard
from arati_control.fc.srot_fc import SrotFC
from arati_control.fc.srot_params import rate_shortfalls
from arati_control.fc.srot_payload import SrotPayload
from arati_localization.localization_inputs import START_FRAME
from arati_control.fc.srot_protocol import SOURCE_COMPID as SROT_SOURCE_COMPID, SOURCE_SYSID as SROT_SOURCE_SYSID

from . import health as _health
from .connection_config import SILENT_BOARD_HINT, resolve_srot_profile
from .vision_tunables import declare_vision_params
from .yaw_source import BoardYaw
from .node_support import HEARTBEAT_WAIT_S, SEPARATOR, SROT_MESSAGE_RATES, _HeartbeatThread, _parse_payload_channels
from arati_runtime.tether import changes


class SetupMixin:
    # Read again at every use: `vision.*` at each vision verb (vision_tunables
    # snapshot), the uplink switches at each tick (node_vision). Every other
    # parameter is read once here, so a live set of one is refused -- rclpy
    # reports success for any declared name, and the manager would carry on
    # with the startup value while the deck believed it had changed.
    LIVE_PARAMS = ('position_uplink', 'velocity_uplink', 'vision.*',
                   'vision_uplink_camera', 'vision_uplink_medium')

    def _on_set_parameters(self, params):
        from rcl_interfaces.msg import SetParametersResult
        params = changes(self, params)     # a declaration is not a change (B-145)
        if not params:
            return SetParametersResult(successful=True)
        fixed = [p.name for p in params
                 if not p.name.startswith('vision.') and p.name not in self.LIVE_PARAMS]
        if fixed:
            return SetParametersResult(successful=False, reason=(
                f'{", ".join(fixed)}: read once at startup -- set it under '
                f'`nodes:` in bringup.yaml and restart. Live here: '
                f'{", ".join(self.LIVE_PARAMS)}'))
        return SetParametersResult(successful=True)

    def _setup_parameters(self) -> None:
        """Declare and read all ROS parameters; resolve the board's serial port."""
        # The board's serial device. '' (default) = find it (/dev/srot, then
        # the CH340 by-id link). Any pymavlink connection string also works:
        #   -p mav_device:=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
        self.declare_parameter('mav_device',       '')
        # Raw MAVLink replay log (.tlog). '' = off; a tag ('gate_am') names the
        # file, which lands beside the scorecards in ARATI_RUN_DIR. Everything
        # the live console shows is derived from this stream, so the log is the
        # stream itself rather than a second copy of the derived numbers.
        self.declare_parameter('record', '')
        # The cameras whose finds are told to the board as places (node_seen.py). '' = none.
        self.declare_parameter('vision_uplink_camera', 'forward,downward')
        # The pool: a course file's stem. Its props are places told and not seen (node_told.py).
        self.declare_parameter('course', '')
        self.declare_parameter('vision_uplink_hz', 25.0)
        # MEDIUM for the uplink bearing. A flat port refracts, so the pinhole
        # model recovers the angle INSIDE the housing and the vehicle needs the
        # angle in the water: `sin(air) = n * sin(water)`. Uncorrected, every
        # bearing on this wire is ~33 % too large off-axis and +10.14 deg at the
        # frame edge on our measured forward lens -- and this module exists to
        # give control gains UNITS, so wrong units defeat its whole purpose.
        # 'water' is the default because that is where the vehicle operates;
        # 'air' is the exact identity, for a bench run.
        self.declare_parameter('vision_uplink_medium', 'water')
        # VELOCITY uplink: the RIEKF's body velocity (/arati/odom) to the
        # board as VISION_SPEED_ESTIMATE, at the rate localization publishes
        # it. The Pi measures; the board integrates at 500 Hz and closes the
        # distance loop. ON by default: the downward camera is the vehicle's
        # velocity sensor, and 68 bytes at 10 Hz is 5.9 % of the host-to-board
        # direction (measured-bars 119). A stock board drops the message; the
        # status topic says which kind of board is listening.
        self.declare_parameter('velocity_uplink', True)
        # POSITION uplink: the RIEKF pose as VISION_POSITION_ESTIMATE, same
        # clock and gating as velocity. OFF by default: no firmware consumes
        # msgid 102 yet. With `reset_counter` bumped on frame changes and fix
        # jumps, so a board integrating deltas never integrates a teleport.
        self.declare_parameter('position_uplink', False)
        # payload_channels: OPTIONAL per-instance labels, "<board_channel>:<name>",
        # e.g. "9:torpedo_1, 10:torpedo_2, 11:dropper_1".
        #
        # It does NOT route anything. `fire(N)` always addresses board channel N
        # (= DO_SET_SERVO param1 = the n in SERVO{n}_ROLE); these names only make
        # logs and the preflight readable. A stale label can mislabel a log line;
        # it cannot send a shot to the wrong channel, which is exactly why the
        # routing map it replaces is gone.
        #
        # MOSTLY SUPERSEDED by SERVO{n}_FUNCTION on the board, which arati_ws now
        # reads at bring-up (SrotPayload.preflight_roles). Prefer setting Function in
        # Bondor: it is stored in the board's NVS, so the payload map travels with the
        # hull instead of living in a launch file that goes stale on a re-wire.
        # This param survives only for names the board's fixed enum cannot express --
        # "torpedo_1" vs "torpedo_2", which share one FUNCTION. When both are present
        # and disagree, the override is used AND a warning names both.
        self.declare_parameter('payload_channels',     '')
        # payload_fire_map: REMOVED. Kept declared ONLY so a launch file still
        # setting it fails loudly -- see _preflight_payload. Silently ignoring it
        # would be the dangerous option, because its channel numbers (1..4, a
        # host-side index) now mean something completely different (1..16, the
        # board channel), and on the default role layout channel 1 is the ARM.
        self.declare_parameter('payload_fire_map',     '')
        # debug:=true raises this node's logger to DEBUG
        self.declare_parameter('debug',            False)
        # allow_fw_behaviour_mismatch: proceed against firmware older than
        # srot_protocol.FW_BEHAVIOUR_REV_REQUIRED. OFF by default and it should stay
        # off. On pre-rev-2 firmware MOVE_STOP COASTS -- it applies zero braking thrust
        # -- and the host-side reverse-leg brake that used to cover that has been
        # removed, so `stop` and every abort would simply not decelerate ten-plus kilograms of hull,
        # with nothing in any log to say why. Setting this true is accepting that.
        self.declare_parameter('allow_fw_behaviour_mismatch', False)
        # Verbose SROT telemetry block period (s); 0 disables. Default 2.0 --
        # the first water test wants a continuous trace to correlate against
        # what the vehicle physically did.
        self.declare_parameter('srot_telemetry_period_s', 2.0)
        # Arm anyway when the depth controller is saturated. Its OWN flag rather
        # than reusing allow_fw_behaviour_mismatch: accepting an unknown firmware
        # revision and accepting full uncommanded heave are different decisions.
        self.declare_parameter('allow_saturated_depth_arm', False)
        self.declare_parameter('allow_unknown_kill_switch', False)
        # The depth floor (issue #52), metres below the surface. Past it for a
        # second while armed, the manager aborts and surfaces, whatever the
        # mission asked for. 0 is off: a floor is a property of the venue, so
        # the deck sets it (under `nodes:` in ~/.arati/bringup.yaml).
        self.declare_parameter('shield_max_depth_m', 0.0)
        declare_vision_params(self)

        mav_device          = str(self.get_parameter('mav_device').value).strip()
        self._payload_fire_map = str(self.get_parameter('payload_fire_map').value)
        self._payload_channels = str(self.get_parameter('payload_channels').value)
        self._debug         = bool(self.get_parameter('debug').value)
        if self._debug:
            try:
                import rclpy.logging
                self.get_logger().set_level(rclpy.logging.LoggingSeverity.DEBUG)
            except Exception as exc:
                self.get_logger().warning(
                    f'debug:=true: could not raise logger level to DEBUG ({exc}); '
                    f'tag will still apply but [MAV ] lines may not print')

        self._profile = resolve_srot_profile(mav_device, logger=self.get_logger(),
                                             role='manager')

    def _setup_mavlink(self) -> None:
        """Open MAVLink connection, wait for heartbeat, pin telemetry rates."""
        self.get_logger().info(
            f'Connecting -> {self._profile["conn"]} ...')
        baud_kw = {'baud': self._profile['baud']} if self._profile['baud'] else {}
        # Identify as an ONBOARD COMPUTER (191) on srot, not as "some GCS" (pymavlink's
        # default 190). The board's LoRa bridge synthesises its filler heartbeat as
        # 255/190 -- the same identity we were using -- so the firmware could not tell
        # the companion from the ground station. Consequence: a DEAD COMPANION with Bondor
        # still connected holds the GCS failsafe open, and the vehicle station-keeps
        # when it should surface. A distinct compid is what lets the firmware key
        # FS_GCS_SYSID/FS_GCS_COMPID on us specifically (their JETSON_FEEDBACK §4).
        #
        # Safe to ship before that firmware lands: the board counts ANY heartbeat whose
        # id is not its own (`msg.compid != MAV_COMPONENT_ID || msg.sysid !=
        # MAV_SYSTEM_ID`, fw mav_commands.cpp:687), so 191 keeps the failsafe fed
        # exactly as 190 did.
        baud_kw['source_system'] = SROT_SOURCE_SYSID
        baud_kw['source_component'] = SROT_SOURCE_COMPID
        # Claim the port BEFORE opening it. On srot every open reboots the flight
        # controller (fc/port_guard.py has the measurements), so a second process
        # touching this device mid-mission is a silent disarm-and-reinit. The
        # kernel does not lock a tty; this does. A non-serial endpoint is a no-op.
        self._port_guard = PortGuard(self._profile['conn'], log=self.get_logger())
        self._port_guard.acquire()
        # A pulled cable used to be permanent (issue #12, item 1). The reader
        # caught the SerialException and retried the dead handle forever;
        # nothing reopened the port. pymavlink's `autoreconnect` reopens a serial
        # device IN PLACE (`mavserial.reset()`, same object, so every holder of
        # `self.master` stays valid) from its WRITE path -- and the heartbeat
        # thread writes at 2 Hz, so it is the reconnect driver. The by-id path
        # survives re-enumeration. Serial only: the UDP class has no such option.
        if str(self._profile['conn']).startswith('/dev/'):
            baud_kw['autoreconnect'] = True
        self.master  = packed_names.follow(mavutil.mavlink_connection(self._profile['conn'], **baud_kw))
        # Bounded, and said out loud (issue #12, item 3). wait_heartbeat() with
        # no timeout hung the node forever after "Connecting" on a powered-but-
        # silent board or the wrong device, with no further log line.
        _hb_deadline = time.monotonic() + HEARTBEAT_WAIT_S
        while self.master.wait_heartbeat(timeout=2.0) is None:
            if time.monotonic() >= _hb_deadline:
                raise RuntimeError(
                    f'no HEARTBEAT on {self._profile["conn"]} in '
                    f'{HEARTBEAT_WAIT_S:.0f}s -- wrong device, wrong baud, or a '
                    f'board that is powered but not running. {SILENT_BOARD_HINT} '
                    f'Check `connect`.')
            self.get_logger().warning(
                f'[NET  ] still waiting for a HEARTBEAT on '
                f'{self._profile["conn"]} ...')
        self.fc = SrotFC(self.master, log=self.get_logger())
        # Heartbeat from here on, before a single slow bring-up step -- see
        # _HeartbeatThread for why it is not a timer.
        self._hb_thread = _HeartbeatThread(
            self.fc.send_heartbeat, log=self.get_logger(),
            alive_fn=self._heartbeat_allowed).start()
        self.fc.allow_saturated_depth_arm = bool(
            self.get_parameter('allow_saturated_depth_arm').value)
        self.fc.allow_fw_behaviour_mismatch = bool(
            self.get_parameter('allow_fw_behaviour_mismatch').value)
        self.fc.allow_unknown_kill_switch = bool(
            self.get_parameter('allow_unknown_kill_switch').value)
        # The round-trip READS (behaviour rev, JS_GAIN_DEFAULT, ...) cannot run
        # here: their replies land in `master.messages`, which only fills while
        # the reader thread drains the link, and it has not started yet. Run
        # here, `check_behaviour_rev` burned its retries and reported UNKNOWN on
        # every startup -- a bring-up check crying wolf about an un-brakeable
        # hull. They run from `_srot_preflight_reads()`, after the reader starts.
        #
        # Rate pinning does work here: `set_message_rate` is fire-and-forget.
        # Without it ATTITUDE sits at the board's 10 Hz default, the ceiling on
        # every host loop.
        for msg_id, hz in SROT_MESSAGE_RATES.items():
            self.fc.set_message_rate(msg_id, hz)

    def _start_recorder(self) -> None:
        """Open the raw .tlog if `record:=<tag>` was given, else leave it None.

        Set before the reader thread starts, because the reader is the sink: a
        recorder attached later would silently miss the startup burst, which is
        where the board's banner, its behaviour revision and the first
        NAMED_VALUE_FLOAT sweep live -- exactly the part of a run you go back to
        the log for.

        Best-effort. A log that cannot be opened must not stop the vehicle from
        flying, so it degrades to no recording with a loud line rather than
        raising out of bring-up.
        """
        self._recorder = None
        tag = (self.get_parameter('record').value or '').strip()
        if not tag:
            return
        try:
            from arati_manager.srot_recorder import SrotRecorder, default_path
            self._recorder = SrotRecorder(
                default_path(tag), log=self.get_logger()).start()
            # BOTH DIRECTIONS, or the log has no decisions in it.
            #
            # The reader thread only ever sees what ARRIVES, so a log fed from
            # it alone holds COMMAND_ACK and no COMMAND_LONG -- measured on the
            # first live capture: 5 acks, 0 commands. That is the same
            # impoverishment the board's own SD log has, and the reason this
            # log exists at all is to hold what the host DECIDED: the verbs it
            # issued, the MANUAL_CONTROL it streamed, the heartbeats that keep
            # the failsafe quiet.
            #
            # `send_callback` is pymavlink's own hook, called after every send
            # with the packed message, so this needs no wrapper around the
            # transport and no change at any of the seven send sites.
            self.master.mav.set_send_callback(
                lambda msg, *_a, **_k: self._recorder.write(msg))
        except Exception as exc:              # noqa: BLE001
            self._recorder = None
            self.get_logger().error(
                f'[REC  ] recording DISABLED -- could not open the log: {exc!r}')

    def _setup_reader_and_warmup(self) -> None:
        """Start the MAVLink reader thread, then wait for the first attitude.

        The reader is the only thread that calls recv_match; every getter reads
        the cache it fills, so nothing can read the board before it starts.
        """
        self._board_said_at = 0.0           # monotonic, the newest line of the board's in the log
        self.prev_state      = {}
        self.last_print_time = 0.0
        # Fast HUD cache: armed/mode/battery reused by the 20 Hz instrument tick
        self._fast_armed  = False
        self._fast_mode   = ''
        self._fast_batt_v = math.nan
        self._start_recorder()          # BEFORE the reader -- it is the sink
        from .link_meter import LinkMeter
        self._link_meter = LinkMeter()  # BEFORE the reader -- it feeds it
        self.reader_thread = threading.Thread(
            target=self.reader_loop, daemon=True)
        self.reader_thread.start()
        # Only NOW can a round-trip read see its reply -- see _setup_mavlink.
        self._srot_preflight_reads()

        # Warmup: wait for the first ATTITUDE and a decoded mode.
        _deadline = time.monotonic() + 4.0
        while time.monotonic() < _deadline:
            if (self.fc.get_attitude() is not None
                    and self.fc.get_mode() != 'UNKNOWN'):
                break
            time.sleep(0.05)
        else:
            self.get_logger().warning(
                '[NET  ] no ATTITUDE or no decoded mode within 4s -- heading and '
                'depth read as absent until it arrives. Check `connect --watch`.')

    def _srot_preflight_reads(self) -> None:
        """SROT bring-up reads that need a reply. Call AFTER the reader thread starts.

        Both of these poll `master.messages`, which only fills while the reader is
        draining the link -- running them any earlier reports a failure that says
        more about our own startup order than about the board. See _setup_mavlink.

        Still before anything that could move: arming is an operator action and
        `SrotFC.arm()` re-checks the rev itself, so this is the early warning, not
        the gate.
        """
        fw_ok, fw_reason = self.fc.check_behaviour_rev()
        if not fw_ok:
            self.get_logger().error(f'[NET  ] {fw_reason}')
        # SET_MESSAGE_INTERVAL is ACCEPTED even when clamped, so read back what
        # the board runs: a host loop sized for a rate it does not get (#615).
        # TUNNEL is a form, not a rate: a board without it answers DENIED and sends
        # its named values plain.
        asked = {mid: hz for mid, hz in SROT_MESSAGE_RATES.items() if mid != packed_names.TUNNEL}
        got = {mid: self.fc.message_interval_hz(mid) for mid in asked}
        short = rate_shortfalls(asked, got)
        for line in short:
            self.get_logger().warning(f'[SROT ] telemetry rate: {line}')
        if not short:
            self.get_logger().info('[SROT ] telemetry rates confirmed by the board')
        # B34: the host clamps every move to its OWN copy of MOVE_CRUISE_MAX.
        # Say so when the board disagrees, or raising the board's cap silently
        # does nothing to autonomous moves.
        cm_ok, cm_reason = self.fc.check_move_cruise_max()
        # Two call sites: rclpy refuses one line that changes severity.
        if cm_ok:
            self.get_logger().info(f'[SROT ] {cm_reason}')
        else:
            self.get_logger().warning(f'[SROT ] {cm_reason}')
        # A board below rev 24 scales our MANUAL_CONTROL by the pilot gain, so set it to
        # full. From rev 24 this writes nothing and the parameter stays the pilot's.
        if not self.fc.set_default_gain():
            self.get_logger().warning(
                '[NET  ] could not confirm JS_GAIN_DEFAULT=1.0 -- MANUAL_CONTROL '
                'may be scaled; check the board is reachable + not mid param-download')
        # DEPTH_P, so the arming guard can convert DEPTH_CMD back into metres of depth
        # error. Read once here rather than inside arm(): a param round-trip on the
        # arming path adds a failure mode to the one call that must not acquire new
        # ones. Absent -> the guard uses the firmware default and says so.
        self.fc.read_depth_p()
        # YAW_REF (fw rev 9). Only LOCKED means ATTITUDE.yaw is a magnetic heading;
        # anything else and an absolute `turn` is aiming at a boot-relative number.
        yr_ok, yr_reason = self.fc.check_yaw_reference()
        # Two call sites: rclpy refuses one line that changes severity.
        if yr_ok:
            self.get_logger().info(f'[SROT ] {yr_reason}')
        else:
            self.get_logger().warning(f'[SROT ] {yr_reason}')
        # A yaw demand the board ACCEPTS and the mixer turns into no thrust: the
        # dead band opens if PILOT_YAW_RATE falls below ~80 deg/s, which is what a
        # params reset does. Written 2026-09-23 and called by nothing until here.
        ya_ok, ya_reason = self.fc.check_yaw_authority()
        # Two call sites: rclpy refuses one line that changes severity.
        if ya_ok:
            self.get_logger().info(f'[SROT ] {ya_reason}')
        else:
            self.get_logger().warning(f'[SROT ] {ya_reason}')
        # Boot announcements that change behaviour (a defaults reset halves the
        # pilot gain and disables the leak failsafe). The board sends them once,
        # in a burst at boot. On USB our own port open reboots it, so the burst
        # is normally here already; if not, ask for it again, and if it still
        # has not come, say that nothing is known rather than print nothing.
        self.fc.request_boot_announcements()
        boot = self.fc.boot_warnings()
        if boot is None:
            self.get_logger().warning(
                '[SROT ] boot announcements NOT SEEN: the board booted before the '
                'manager was listening, and this firmware does not repeat them. A '
                'params reset (half pilot gain, leak failsafe off) would not show. '
                'To read them: stop the manager, then `ros2 run arati_manager '
                'connect --watch` -- opening the USB port reboots the board, and '
                'the burst prints.')
        for sev, txt in boot or []:
            self.get_logger().error(f'[SROT ] board said at boot (sev {sev}): {txt}')

    def _setup_yaw_source(self) -> None:
        """Heading comes from the board's own fused attitude (yaw_source.py)."""
        self.yaw_source = BoardYaw(self.fc)
        self.get_logger().info(SEPARATOR)
        self.get_logger().info(' ARATI AUV MANAGER')
        self.get_logger().info(
            ' Autopilot: SROT board  ·  firmware: Hengla  ·  link: USB serial')
        self.get_logger().info(
            f' Connection: {self._profile["conn"]}'
            + (f' @ {self._profile["baud"]}' if self._profile.get('baud') else ''))
        if self._debug:
            self.get_logger().info(
                ' DEBUG TRACE: ON  -- per-command [MAV <fn> cmd=<verb>] '
                'lines will print on every outbound MAVLink frame')
        self.get_logger().info(
            f' MAVLink: sys={self.master.target_system} '
            f'comp={self.master.target_component}  (v2.0)')
        self.get_logger().info(' Heading: the board\'s fused ATTITUDE')
        self.get_logger().info(SEPARATOR)

    def _preflight_payload(self) -> None:
        """Payload: board channels over MAVLink (DO_SET_SERVO), read off the board.

        There is no separate payload board. fire(N) addresses board channel N
        (= the n in SERVO{n}_ROLE); which channels are fireable is read from
        the board at bring-up, never assumed.
        """
        # A launch still passing the removed routing param must STOP, not be
        # quietly ignored: its numbers were host-side indices 1..4, and the same
        # numbers now address board channels 1..4 -- which on the default role
        # layout are the on-board ARM. Failing closed here is the whole migration.
        if self._payload_fire_map.strip():
            self._payload = None
            self.get_logger().error(
                '[PAYLOAD] REFUSING TO ARM THE PAYLOAD: `payload_fire_map` is set '
                f'({self._payload_fire_map!r}) but that parameter was REMOVED. '
                'fire(N) addresses BOARD channel N directly (N = DO_SET_SERVO '
                'param1 = the n in SERVO{n}_ROLE), so the old 1..4 channel numbers '
                'point at completely different hardware -- on the default role '
                'layout, at the manipulator arm. Delete payload_fire_map and pass '
                'the real board channels to fire(); use payload_channels:="9:torpedo_1, '
                '11:dropper_1" if you want names in the logs. Payload DISABLED.')
            return
        names = _parse_payload_channels(self._payload_channels, self.get_logger())
        self._payload = SrotPayload(self.fc, log=self.get_logger(), names=names)
        # Read every channel role off the board NOW, so a mission aimed at the
        # arm is caught on the deck rather than mid-drop.
        try:
            self._payload.preflight_roles()
        except Exception as exc:                # noqa: BLE001 -- advisory only
            self.get_logger().warning(
                f'[PAYLOAD] could not read channel roles: {exc!r} -- fire() '
                f'FAILS CLOSED on any channel whose role it cannot read')

    def _setup_vision_pool(self) -> None:
        """Initialise the lazy per-camera VisionState pool."""
        self._vision_states: dict = {}
        self._vision_lock         = threading.Lock()

    def _setup_heartbeat_and_payload(self) -> None:
        """Build the Arati facade. The >=1 Hz MAVLink HEARTBEAT the board
        needs is sent by _hb_thread; nothing streams RC on this backend."""
        # Lazy DistanceState bridge for calc_distance (built on first use so
        # single-camera / no-distance runs never create the service clients).
        self._distance_state = None

        # Subscribed now, not on first use: a lazily built bridge has heard
        # nothing yet, so the first `locate` would always read "no state".
        from .localization_state import LocalizationBridge
        self._localization_bridge = LocalizationBridge(self)
        self._start_heading_pub = self.create_publisher(
            HeadingAnchor, '/arati/localization/heading', 1)
        self._start_fix_pub = self.create_publisher(
            PointStamped, '/arati/localization/fix', 10)
        self.arati = Arati(
            self.fc,
            log=self.get_logger(),
            yaw_source=self.yaw_source,
            vision_state_provider=self._vision_state_for,
            distance_provider=self._distance_state_for,
            payload=self._payload,
            localization_provider=self._localization_state,
            travel_provider=self._travel_now,
            around_provider=self._around_now,
            start_declarer=self._declare_start,
        )
        self.arati.before_going_to = self._agree_on
        self.arati.ways_provider = self._way_from_here

    def _localization_state(self):
        """The newest fresh LocalizationState, or None. Injected into Arati
        as localization_provider."""
        bridge = getattr(self, '_localization_bridge', None)
        return bridge.latest() if bridge is not None else None

    def _declare_start(self, kind, x_m, y_m, heading_deg, sigma_m):
        """Send `start_at`'s heading or position to localization, as a mission's anchor
        and fix do. Injected into Arati as start_declarer; the heading's offset, or why not."""
        yaw = self.yaw_source.read_yaw()
        if yaw is None:
            return 'no fresh heading from the board'
        if kind == 'heading':
            self._told_bearing = math.radians(float(yaw) - float(heading_deg))
            msg = HeadingAnchor(board_yaw_deg=float(yaw), absolute_yaw_deg=float(heading_deg))
            msg.header.frame_id = 'pool'
        else:
            msg = PointStamped(point=Point(x=float(x_m), y=float(y_m), z=float(sigma_m)))
            msg.header.frame_id = START_FRAME
        # Now, not the board's capture time: the hull is still, and localization
        # refuses a stamp its own clock has not reached.
        msg.header.stamp = self.get_clock().now().to_msg()
        (self._start_heading_pub if kind == 'heading' else self._start_fix_pub).publish(msg)
        return math.remainder(float(heading_deg) - float(yaw), 360.0)

    def _distance_state_for(self):
        """Return (build on first call) the DistanceState bridge to the downward
        optical-flow estimator. Injected into Arati as distance_provider."""
        if self._distance_state is None:
            from .distance_state import DistanceState
            self._distance_state = DistanceState(self, camera='downward')
            self.get_logger().info('[DIST ] DistanceState bridge built (downward)')
        return self._distance_state

    def _setup_publishers(self) -> None:
        """Every topic the node publishes about the vehicle, and the IMU clock map."""
        self.state_publisher = self.create_publisher(
            AratiState, '/arati/state', 10)
        # PM2, the thruster pack (over ESP-NOW from the second board), on its
        # own standard topic: a field added to AratiState left every bag
        # recorded before it undecodable (0 of 39534, 2026-11-22).
        from sensor_msgs.msg import BatteryState
        # Beside /arati/state, whose fields the old bags fix: the heading the board holds, NaN while it holds none.
        from std_msgs.msg import Float32
        self._Float32 = Float32
        self.held_heading_publisher = self.create_publisher(Float32, '/arati/held_heading', 10)
        self.thruster_pack_publisher = self.create_publisher(
            BatteryState, '/arati/thruster_pack', 10)
        # Leak, kill and the barometer, decoded once (node_telemetry.safety_of),
        # on their own topic for the same reason.
        from arati_interfaces.msg import AratiSafety
        self.safety_publisher = self.create_publisher(AratiSafety, '/arati/safety', 10)
        # The board's running move (#615), on its own topic for the same reason.
        from arati_interfaces.msg import MoveReport
        self._MoveReport = MoveReport
        self.move_report_publisher = self.create_publisher(
            MoveReport, '/arati/move_report', 10)

        # Body-frame angular rates for the downward optical-flow distance
        # estimator (rotation compensation). Vector3Stamped: x=pitch_rate,
        # y=roll_rate, z=yaw_rate (rad/s); header.stamp = sample time so the
        # vision node can interpolate the rate to each flow frame-pair. Sourced
        # from the board's ATTITUDE (pinned 50 Hz) -- see get_angular_rates.
        from geometry_msgs.msg import Vector3Stamped
        self._Vector3Stamped = Vector3Stamped
        self.imu_rates_publisher = self.create_publisher(
            Vector3Stamped, '/arati/imu_rates', 10)
        # The FULL inertial sample, for the invariant filter in
        # arati_localization. A SEPARATE topic from `/arati/imu_rates`
        # deliberately: that one is the flow node's de-rotation feed, shaped
        # (pitch, roll, yaw) for its interpolator, and re-shaping it would
        # break a working consumer to save one publisher. This one is standard
        # `sensor_msgs/Imu` in body axes, which is what every estimator and
        # every ROS tool already expects.
        from sensor_msgs.msg import Imu
        self._Imu = Imu
        self.imu_publisher = self.create_publisher(Imu, '/arati/imu', 10)
        # The demand last SENT to the thrusters (srot only): x = forward,
        # y = lateral, in [-1, 1]; NaN = unknown (a board primitive owns it, or
        # no frame is in force). The command-velocity model in
        # arati_localization learns speed from it while flow works and aids
        # the filter with it when flow refuses. Unknown must reach the consumer
        # as unknown -- silence would read as "the last value still holds".
        self.demand_publisher = self.create_publisher(
            Vector3Stamped, '/arati/demand', 10)
        # Frame-to-command (bead a2c): one message per vision command, stamped
        # with the capture time of the frame it acted on; x is that frame's
        # age at the instant the command left, measured in the board driver.
        self.command_frame_publisher = self.create_publisher(
            Vector3Stamped, '/arati/command_frame', 10)
        self._command_frame_n = 0
        self._imu_rpy_warned = False
        self._imu_last_ms = None
        # Board-clock -> host-clock mapping for the IMU stamp. See
        # _imu_rates_tick: the board's own interval has sd 0.00 ms where
        # arrival has sd 6.67, so the sender's clock is the better time base.
        from arati_vision.flow.flow_timing import ClockMap
        self._imu_clock = ClockMap(window_s=20.0, min_pairs=40)
        self._imu_clock_fit_t = 0.0
        # (mapped board time, monotonic instant it was computed) or None.
        self._board_stamp = None
        self._imu_clock_ok = False
        # Board-stamped headings, host clock, for rotating a flow sample by the
        # heading at its capture (flow_path.heading_at). About 2 s at 100 Hz.
        self._yaw_history = collections.deque(maxlen=200)
        # The same samples' body rates, (t, p, q, r) rad/s: the lever arm is
        # removed with the rate at a frame's capture (flow_path.rates_at).
        self._rate_history = collections.deque(maxlen=200)
        self._imu_clock_warned = False

        # Per-thruster RPM, srot only. The bench runbook's step 1 asks for this and
        # it did not exist: SrotFC.telemetry() decoded RPM but had no production
        # caller, so `leak`, `water_temp_c` and `rpm` never reached ROS at all.
        #
        # It was also unreachable until firmware behaviour rev 2. ESC_STATUS (291)
        # was removed from upstream `common`, and pymavlink SILENTLY discards any
        # msgid missing from its CRC-extra table -- so the board could stream RPM
        # perfectly while the host read nothing, indistinguishable from an ESC
        # fault. Rev 2 emits ESC_TELEMETRY_1_TO_4 / _5_TO_8, which do decode, and
        # SrotFC.telemetry() already had the fallback written and waiting.
        #
        # int32 rather than uint16: the board sends magnitude (the ESC_TELEMETRY
        # field is unsigned) and direction lives in the commanded value, so a
        # consumer must not read these as signed velocity.
        self._leak_latched = False
        self._srot_block_last = 0.0
        self._srot_prev_fields = None
        self._srot_block_period = float(
            self.get_parameter('srot_telemetry_period_s').value)
        from std_msgs.msg import Int32MultiArray
        self._Int32MultiArray = Int32MultiArray
        self.esc_rpm_publisher = self.create_publisher(
            Int32MultiArray, '/arati/esc_rpm', 10)
        # ESC temperatures, deg C per channel, NaN where an ESC has not reported:
        # in the bag beside the RPM, so heat is graded after a run, not just seen.
        from std_msgs.msg import Float32MultiArray
        self._Float32MultiArray = Float32MultiArray
        self.esc_temp_publisher = self.create_publisher(
            Float32MultiArray, '/arati/esc_temp', 10)
        # The link itself, for the operator (link_meter.py).
        from arati_interfaces.msg import BoardLink
        self.board_link_publisher = self.create_publisher(BoardLink, '/arati/board_link', 10)
        # The hold scored live from the board's CTRL_TRACE against the water bars, once
        # a second (arati_control/hold_score.py; Batighor's Hold instrument).
        from std_msgs.msg import String as _HoldString
        from arati_control.hold_score import LiveHold
        self._live_hold = LiveHold()
        self._hold_armed = None
        self.hold_score_publisher = self.create_publisher(_HoldString, '/arati/hold_score', 10)
        # The flare order the operator sent over LoRa (fw comms/flare_order.h).
        # TRANSIENT_LOCAL so a mission that subscribes late still gets the last one;
        # the JSON carries latched_at, so a late reader can refuse an old order.
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self._String = String
        self.flare_order_publisher = self.create_publisher(
            String, '/arati/flare_order',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._flare_key = None

    def _setup_health_and_watchdogs(self) -> None:
        """The health board, the executor liveness stamp and the mission keep-alive."""
        # HEALTH. 1 Hz, and it only speaks when the vehicle's overall state
        # CHANGES -- a board that logs every second is a board nobody reads,
        # and the transition is the event worth seeing.
        self._health = _health.HealthBoard()
        self._register_health()
        self._publish_static_frames()
        self._health_last = None
        from diagnostic_msgs.msg import DiagnosticArray
        self._diagnostics_pub = self.create_publisher(DiagnosticArray,
                                                      '/diagnostics', 10)
        self.create_timer(1.0, self._health_tick, callback_group=self.timer_group)
        # Issue #13: executor liveness (gates the heartbeat) and the mission
        # keep-alive watchdog. Each in its OWN group, so neither the blocking
        # timer_group callbacks nor a slow SURFACE mode change can stall the
        # liveness stamp.
        self._liveness_group = MutuallyExclusiveCallbackGroup()
        self._watchdog_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.2, self._stamp_executor_alive,
                          callback_group=self._liveness_group)
        self._mission = {'attached': False, 'name': '', 'seen': 0.0}
        self._shield_max_depth_m = float(
            self.get_parameter('shield_max_depth_m').value)
        if self._shield_max_depth_m > 0.0:
            self.get_logger().info(f'[SHLD ] depth floor '
                                   f'{self._shield_max_depth_m:.2f} m')
        else:
            self.get_logger().warning(
                '[SHLD ] no depth floor (shield_max_depth_m is 0): nothing '
                'below the mission stops a dive past the pool')
        # Undecided until the board's first heartbeat says armed or not (#98).
        self._boot_latch = 'pending'
        from std_msgs.msg import String as _String
        self.create_subscription(_String, '/arati/mission_alive',
                                 self._on_mission_alive, 10,
                                 callback_group=self._watchdog_group)
        self.create_timer(0.5, self._mission_watchdog_tick,
                          callback_group=self._watchdog_group)
        # (No heartbeat timer: it runs on `_hb_thread`, started in _setup_mavlink,
        #  because this group also holds callbacks that block for seconds.)

    def _setup_telemetry_timers(self) -> None:
        """The 2 Hz telemetry tick, the 20 Hz state tick and the IMU samples as they arrive."""
        self.create_timer(0.5,  self.telemetry_tick,   callback_group=self.timer_group)
        self.create_timer(1.0,  self.board_link_tick,  callback_group=self.timer_group)
        self.create_timer(1.0,  self.hold_score_tick,  callback_group=self.timer_group)
        # Fast tick: 20 Hz HUD compass + depth (ATTITUDE pinned to 50 Hz).
        # Separate callback group so it can fire between telemetry ticks.
        self.fast_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.05, self._fast_state_tick, callback_group=self.fast_group)
        # The gyro goes out when it arrives: the reader thread triggers this.
        self._gyro_arrived = self.create_guard_condition(
            self._imu_rates_tick, callback_group=self.fast_group)

    def _setup_uplinks(self) -> None:
        """What the host tells the board: the vision target, the velocity and the position."""
        # Always there, whatever `vision_uplink_camera` says at start: it is live, and the tick
        # reads it each time.
        self.create_timer(1.0 / max(1.0, float(self.get_parameter('vision_uplink_hz').value)),
                          self._seen_tick, callback_group=self.timer_group)
        from std_msgs.msg import String
        self._around_publisher = self.create_publisher(String, '/arati/around', 10)
        self.create_subscription(String, '/arati/around/mark', self._on_around_mark, 10,
                                 callback_group=self.timer_group)
        from arati_vision.qos import LATCHED
        self._setup_told(LATCHED)
        self.create_timer(0.2, self._around_tick, callback_group=self.timer_group)
        from sensor_msgs.msg import Range
        self.create_subscription(Range, '/arati/vision/downward/floor_height', self._on_floor_height, 10,
                                 callback_group=self.timer_group)
        from arati_interfaces.msg import DetectionFrame
        from arati_vision.qos import DETECTIONS
        self.create_subscription(DetectionFrame, '/arati/vision/forward/ranged', self._on_two_eyes, DETECTIONS,
                                 callback_group=self.timer_group)
        # Subscribed unconditionally, gated per message on the parameter, so
        # `ros2 param set ... velocity_uplink true` works mid-run -- the
        # startup-only-timer defect this file has already had once.
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TwistWithCovarianceStamped
        from std_msgs.msg import String
        from arati_vision.qos import LATCHED
        # What the operator sees of it (#602): each velocity actually sent, and
        # why it is not sending, latched so a late Batighor reads it.
        self.vel_uplink_publisher = self.create_publisher(
            TwistWithCovarianceStamped, '/arati/velocity_uplink', 10)
        self.vel_uplink_status_publisher = self.create_publisher(
            String, '/arati/velocity_uplink/status', LATCHED)
        self.control_flow_request_publisher = self.create_publisher(
            String, '/arati/flow/control_velocity_request', 2)
        self.create_timer(0.5, self._control_flow_request_tick,
                          callback_group=self.timer_group)
        self._vel_uplink_n = 0
        self._pos_uplink_n = 0
        self._pos_reset = 0
        self._pos_last = None
        self.create_subscription(Odometry, '/arati/odom',
                                 self._on_odom_uplink, 10,
                                 callback_group=self.timer_group)
        # The camera's own flow, for a board that runs its own estimator and
        # says so (FLOW_CAP). Best effort, as the flow node publishes it.
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy
        self._flow_uplink_n = 0
        self.create_subscription(
            TwistWithCovarianceStamped, '/arati/vision/downward/control_velocity',
            self._on_control_flow,
            QoSProfile(depth=2, reliability=QoSReliabilityPolicy.BEST_EFFORT),
            callback_group=self.timer_group)
        # The flow path: the track the downward camera alone says the hull
        # drove, beside the filter's odometry (arati_control/flow_path.py).
        from geometry_msgs.msg import PointStamped
        from arati_control.flow_path import FlowPath
        self._flow_path = FlowPath()
        self._flow_path_armed = None
        self._flow_path_pub_s = self._flow_path_status_s = 0.0
        self.flow_path_publisher = self.create_publisher(PointStamped, '/arati/flow_path', 10)
        self.flow_path_status_publisher = self.create_publisher(
            String, '/arati/flow_path/status', 10)
        # From a timer, not the sample callback: a camera that stops sending
        # must still show its gap growing.
        self.create_timer(0.1, self._flow_path_status_tick, callback_group=self.timer_group)
        self.create_subscription(
            TwistWithCovarianceStamped, '/arati/vision/downward/velocity',
            self._on_flow_path, 10, callback_group=self.timer_group)
        # The board's own velocity model (VM_V, firmware rev 21): the velocity its
        # thrusters say the hull has, learnt from the camera and carried through a
        # camera gap. The filter leans on it when flow is stale; Batighor shows
        # which source carries it.
        self._TwistCov = TwistWithCovarianceStamped
        self._BoardVelocityStatus = String
        self.board_velocity_publisher = self.create_publisher(
            TwistWithCovarianceStamped, '/arati/board_velocity', 10)
        self.board_velocity_status_publisher = self.create_publisher(
            String, '/arati/board_velocity/status', 10)
        self.create_timer(0.05, self._board_velocity_tick, callback_group=self.timer_group)
        # Which point a flow hold holds: anchor ID, reacquisitions, state, loss
        # cause, displacement sigma, last camera capture (fc.hold_report).
        self.pos_hold_publisher = self.create_publisher(String, '/arati/pos_hold', 10)
