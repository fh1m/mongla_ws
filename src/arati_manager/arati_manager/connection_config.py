#!/usr/bin/env python3
"""How the manager finds the SROT board.

The board plugs into the Pi over ONE USB Type-C cable (a CH340 at 115200).
`resolve_srot_profile()` turns that into a pymavlink ``{'conn', 'baud'}``:

  1. ``mav_device`` set           -> use it (a device path or any pymavlink conn)
  1b. Kutum's router is running   -> its endpoint (``router_active``)
  2. exactly one SROT-like serial -> use it (``find_srot_serial``, refuses to guess)
  3. MAVLink arriving on UDP 14550 -> a serial->UDP bridge on another host
  4. nothing                       -> the UDP listener, and say so LOUDLY

Override: ``-p mav_device:=/dev/srot`` or ``-p mav_device:=udpin:0.0.0.0:14550``.
A bench build with ``SROT_USB_1MBAUD`` runs at 1 Mbaud: set ``SROT_USB_BAUD=1000000``.
"""

import os
import socket
import time
from glob import glob


MAV_UDP_PORT = 14550    # where a bridged board's MAVLink arrives


# ---------------------------------------------------------------------- #
#  SROT board serial (direct USB Type-C)                                  #
# ---------------------------------------------------------------------- #
# The SROT board (ESP32 DevKit V1) plugs straight into the Pi over USB Type-C
# at 115200. ESP32 DevKit boards enumerate via a CP210x (Silicon Labs),
# CH340/CH9102 (WCH), or a native ESP32 USB-CDC bridge, so we glob all three by
# stable by-id name first, then fall back to raw ttyUSB/ttyACM nodes.
_SROT_BY_ID_GLOBS = (
    # Most specific first -- `_first_existing` takes the first match, so anything
    # that can only be the SROT board must be probed before a generic pattern.
    '/dev/serial/by-id/*SROT*',
    '/dev/serial/by-id/*CP2102*',
    '/dev/serial/by-id/*CP210*',
    '/dev/serial/by-id/*Silicon_Labs*',
    '/dev/serial/by-id/*CH340*',
    '/dev/serial/by-id/*CH910*',
    '/dev/serial/by-id/*USB_Single_Serial*',
    # The board's ESP32 DevKit uses a plain CH340 whose by-id name is the generic
    # `usb-1a86_USB_Serial-if00-port0` (no "CH340" literal). Match it by the WCH VID
    # (1a86) and the generic "USB_Serial" string -- these are STABLE across re-enum,
    # unlike the raw ttyUSB<n> node.
    '/dev/serial/by-id/*1a86*',
    '/dev/serial/by-id/*USB_Serial*',
    # `*Espressif*` and `*ESP32*` are DELIBERATELY ABSENT. The SROT board is a
    # CH340, so those two patterns never match it -- all they could ever do is
    # grab a DIFFERENT Espressif device and then block at wait_heartbeat on it.
    #
    # The right long-term fix is a `SROT`-branded USB product descriptor in the
    # firmware, which is why `*SROT*` is probed first and for free.
)
_SROT_RAW_FALLBACK = (
    '/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyACM0', '/dev/ttyACM1',
)
# The vehicle build runs 115200. Measured 2026-12-14 (#720) through this CH340,
# 60 s disarmed: 1 Mbaud and 460800 corrupt frames (BAD_DATA 0.2-2/s, garbage
# message ids); 115200 had none, with srot #166's diagnostic cuts keeping it
# out of the 87 %-full state that prompted the trial. One copy: the router
# (kutum/system/mavlink-router/main.conf), the link meter and every tool read
# this; test_srot_protocol_drift compares it with the firmware's vehicle env.
SROT_BAUD = 115200
SROT_BAUD_FAST = 1000000

# A baud mismatch raises nothing: every frame fails CRC and the board looks
# dead. Every "no heartbeat" message says so, first.
SILENT_BOARD_HINT = (
    f'Check the speed first: the link runs at {SROT_BAUD} baud, so the board must run '
    f'the vehicle build; a build with SROT_USB_1MBAUD runs at {SROT_BAUD_FAST}, '
    f'and a tool or Bondor opening the board at another speed hears nothing and reports no error.')


def srot_serial_baud() -> int:
    """Baud for the direct USB build selected for this bench session."""
    value = os.environ.get('SROT_USB_BAUD', str(SROT_BAUD)).strip()
    if value not in (str(SROT_BAUD), str(SROT_BAUD_FAST)):
        raise ValueError(f'SROT_USB_BAUD={value!r}: use {SROT_BAUD} or {SROT_BAUD_FAST}')
    return int(value)


# A udev symlink naming the board: on Kutum, the one CH340 on any USB port
# (`kutum/system/udev/99-srot.rules`).
SROT_UDEV_LINK = '/dev/srot'

# Kutum's MAVLink router (srot-router.service, kutum/system/mavlink-router/
# main.conf) holds the board's serial port while the board is plugged in, and
# shares it: the manager on its own UDP endpoint, the operator tools on the TCP
# server (any number at once), Bondor over the network. With it running, an
# open of the serial port would reset the board under the router, so the
# router's endpoint wins over a serial port that is present.
# test_the_router_endpoints_match_the_router_config reads the config file;
# the port is PortGuard's, which refuses a serial open while the router runs.
from arati_control.fc.port_guard import ROUTER_TCP_PORT  # noqa: E402
ROUTER_TOOL_CONN = f'tcp:127.0.0.1:{ROUTER_TCP_PORT}'
ROUTER_MANAGER_CONN = 'udpin:127.0.0.1:14551'


def router_active(timeout: float = 0.3) -> bool:
    """True when Kutum's router accepts a connection on its local TCP port."""
    try:
        with socket.create_connection(('127.0.0.1', ROUTER_TCP_PORT), timeout=timeout):
            return True
    except OSError:
        return False


class AmbiguousSrotSerial(RuntimeError):
    """More than one device could be the SROT board -- refuse to guess (#20)."""


def _distinct(paths) -> list:
    """Paths that are different DEVICES (a by-id link and its ttyUSB are one)."""
    seen, out = set(), []
    for p in paths:
        real = os.path.realpath(p)
        if real not in seen:
            seen.add(real)
            out.append(p)
    return out


def find_srot_serial() -> str | None:
    """The SROT board's serial path, None if absent -- and REFUSES to guess.

    ISSUE #20. The board's bridge is a plain CH340 with NO serial number, so
    its by-id name is shared by every CH340 on the machine -- an ESC flasher, a
    LoRa dongle, a spare ESP32 DevKit. This used to return the FIRST match, and
    opening the wrong one resets whatever it is (DTR) and then hung in
    wait_heartbeat. Order now:

      1. `/dev/srot` -- the udev link for this board's physical port, if made
      2. a SROT-branded by-id name (the firmware ask) -- unique by construction
      3. the generic patterns TOGETHER, de-duplicated by device: exactly one ->
         use it, unless a raw node no by-id link names exists beside it (two
         CH340s sharing one link); more than one -> AmbiguousSrotSerial
      4. raw ttyUSB/ACM nodes, under the same one-or-refuse rule
    """
    if os.path.exists(SROT_UDEV_LINK):
        return SROT_UDEV_LINK
    branded = _distinct(sorted(glob('/dev/serial/by-id/*SROT*')))
    if len(branded) == 1:
        return branded[0]
    generic = []
    for pattern in _SROT_BY_ID_GLOBS:
        generic += sorted(glob(pattern))
    raw = _distinct([p for p in _SROT_RAW_FALLBACK if os.path.exists(p)])
    tiers = (_distinct(branded + generic), raw)
    for found in tiers:
        if len(found) == 1 and found is tiers[0]:
            # A generic link is unique, the device behind it need not be: two
            # serial-less CH340s share one by-id name, and the kernel gives it
            # to whichever enumerated last. A raw node that no by-id link names
            # has no identity, so it may be the board.
            named = {os.path.realpath(p) for p in glob('/dev/serial/by-id/*')}
            unnamed = [p for p in raw if os.path.realpath(p) not in named]
            found = _distinct(found + unnamed)
        if len(found) == 1:
            return found[0]
        if len(found) > 1:
            raise AmbiguousSrotSerial(
                f'{len(found)} devices could be the SROT board: {found}. Opening '
                f'the wrong one RESETS it. Unplug the others, pass '
                f'mav_device:=<path>, or install kutum/system/udev/99-srot.rules '
                f'(-> {SROT_UDEV_LINK}) with only the board plugged in.')
    return None


SROT_UDP_CONN = f'udpin:0.0.0.0:{MAV_UDP_PORT}'


def probe_udp_mavlink(port: int, timeout: float = 2.0) -> str:
    """Tri-state: ``'mavlink'`` | ``'busy'`` | ``'silent'``.

    Deliberately stronger than "is the port in use". A bound port only says some
    process on THIS host holds the socket; it says nothing about a board on the
    other end. So bind, wait for a real datagram, and check the MAVLink magic
    (0xFD v2 / 0xFE v1) before claiming the board is there.

    ``'busy'`` is a THIRD answer and not a failure, which matters: MEASURED here
    2026-08-03, a leftover `arati_manager start` from a previous run still held
    14550 (a `timeout` had killed the `ros2 run` wrapper but not its child). The
    probe could not bind, reported "no board", and then pymavlink bound the very
    same port a second later and streamed fine -- a flatly self-contradicting
    startup. Collapsing "I could not look" into "nothing is there" is how a
    diagnostic ends up lying, so it gets its own value.
    """
    sample = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sample.bind(('0.0.0.0', int(port)))
    except OSError:
        sample.close()
        return 'busy'
    deadline = time.monotonic() + timeout
    try:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return 'silent'
            sample.settimeout(remaining)
            try:
                data, _addr = sample.recvfrom(4096)
            except socket.timeout:
                return 'silent'
            except ConnectionRefusedError:
                # ECONNREFUSED on a *receiving* UDP socket, which reads as nonsense
                # until you know the mechanism: when the previous probe socket closed,
                # the sender kept transmitting, the kernel answered ICMP
                # port-unreachable, and that queued error is delivered to the NEXT
                # socket bound to the same port -- on its first recv, immediately.
                #
                # MEASURED: swallowing it as "silent" made this probe flaky in a way
                # that mattered -- 3 of 6 back-to-back attempts returned 'silent' in
                # 0.02 s while the board was streaming ~90 datagrams/s, so
                # bringup_check printed "no MAVLink on UDP" three lines above a
                # healthy heartbeat read over that very link. A gate that
                # contradicts itself is a gate people stop believing.
                #
                # It is a stale notification about a socket that no longer exists,
                # so the only correct response is to keep waiting.
                continue
            except OSError:
                return 'silent'
            # Look for the MAVLink magic ANYWHERE in the datagram, and keep waiting
            # if this one has none -- do not judge on the first byte of the first
            # datagram.
            #
            # MEASURED, and it is the same fact that bit the BAD_DATA analysis: the
            # serial->UDP bridge chunks the serial stream at arbitrary offsets, so only
            # ~77% of datagrams begin on a message boundary. Testing `data[0]` alone
            # therefore returned 'silent' on roughly a quarter of attempts -- in
            # 0.02 s, against a board streaming ~90 datagrams/s. Back-to-back runs
            # gave mavlink/silent/mavlink/silent at random, which is exactly the kind
            # of intermittent that gets diagnosed as a hardware fault.
            if data and (0xFD in data or 0xFE in data):
                return 'mavlink'
    finally:
        try:
            sample.close()
        except OSError:
            pass


def resolve_srot_profile(mav_device: str = '', *, logger=None,
                         udp_probe_s: float = 2.0, role: str = 'tool') -> dict:
    """{'conn','baud'} for the SROT board -- auto-detects serial OR UDP.

    ``mav_device`` overrides everything and takes EITHER form:
      * a device path      -- ``/dev/ttyUSB0``, ``/dev/serial/by-id/...`` (baud added)
      * any pymavlink conn -- ``udpin:0.0.0.0:14550``, ``udpout:192.168.2.2:14550``,
                              ``tcp:...`` (no baud)

    Auto order, and the order is the point:

      1. **local USB serial** -- the designed transport (`srot-architecture.md`):
         one Type-C cable, no Pi, and MEASURED at zero BAD_DATA against ~8-9% over
         the bridge. If the cable is there, it always wins.
      2. **UDP 14550** -- the board on another host behind a serial->UDP
         bridge. Probed by waiting for an actual MAVLink
         datagram, not by checking whether the port is bound.
      3. neither -- return the UDP listener and say so LOUDLY. A board plugged in a
         moment later over USB will not be picked up by this call, so the message
         has to name the override rather than imply patience will fix it.
    """
    if mav_device:
        baud = srot_serial_baud() if mav_device.startswith('/dev/') else None
        if logger:
            how = f'serial @ {baud}' if baud else 'network endpoint'
            logger.info(f'[NET  ] SROT mav_device override -> {mav_device} ({how})')
        return {'conn': mav_device, 'baud': baud}

    if router_active():
        conn = ROUTER_MANAGER_CONN if role == 'manager' else ROUTER_TOOL_CONN
        if logger:
            logger.info(f'[NET  ] SROT: through the Kutum router -> {conn} '
                        f'(srot-router.service holds the serial port)')
        return {'conn': conn, 'baud': None}

    path = find_srot_serial()
    if path is not None:
        baud = srot_serial_baud()
        if logger:
            logger.info(f'[NET  ] SROT: auto-detected USB serial {path} @ {baud}')
        return {'conn': path, 'baud': baud}

    state = probe_udp_mavlink(MAV_UDP_PORT, udp_probe_s) if udp_probe_s > 0 \
        else 'silent'

    if state == 'mavlink' and logger:
        logger.info(
            f'[NET  ] SROT: no local USB serial, but MAVLink IS arriving on UDP '
            f'{MAV_UDP_PORT} -- using {SROT_UDP_CONN} (board behind '
            f'a serial->UDP bridge). Link quality is measurably worse than direct USB; '
            f'prefer the Type-C cable for a water run.')
    elif state == 'busy' and logger:
        # Almost always a leftover manager from a previous run. Naming that first
        # is the difference between a 10-second fix and a hardware hunt.
        logger.warn(
            f'[NET  ] SROT: UDP {MAV_UDP_PORT} is already held by another '
            f'process, so the board could not be probed. Using {SROT_UDP_CONN} '
            f'anyway -- if a previous `arati_manager start` is still running, this '
            f'node will get NOTHING and block at wait_heartbeat. Check with: '
            f'ss -lunp | grep {MAV_UDP_PORT}')
    elif logger:
        logger.error(
            f'[NET  ] SROT: NO BOARD FOUND -- no USB-serial device, and no MAVLink on '
            f'UDP {MAV_UDP_PORT} in {udp_probe_s:.0f}s. Falling back to '
            f'{SROT_UDP_CONN}; the node will BLOCK at wait_heartbeat until something '
            f'arrives. Plug in the SROT Type-C cable, or name the link explicitly with '
            f'-p mav_device:=/dev/serial/by-id/<yours>  |  '
            f'-p mav_device:={SROT_UDP_CONN}')
    return {'conn': SROT_UDP_CONN, 'baud': None}
