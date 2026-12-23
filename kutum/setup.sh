#!/usr/bin/env bash
# Make a Raspberry Pi 5 + Hailo-8 into Kutum, the vehicle's compute module.
# Ubuntu 24.04 (Noble) + ROS 2 Jazzy. Idempotent: run it again after any change.
#
#   sudo kutum/setup.sh --system the machine half: apt packages, the Hailo
#                                driver, firmware and runtime, the files in
#                                kutum/system/, what boots -- then the user
#                                half below. A fresh machine needs only this.
#   kutum/setup.sh               the user half alone: Python pins, HailoRT
#                                bindings, the shell lines. No sudo.
#
# Then `kutum/deploy.sh` (from the dev box) syncs, builds and gates the stack,
# and `kutum/doctor.sh` says whether the machine still matches this file.
#
# The traps each step avoids are written up in
# .claude/context/kutum/pi-and-env-traps.md (E1-E5).
#
# Not `set -u`: ROS's own setup files reference unbound variables
# (AMENT_TRACE_SETUP_FILES), and nounset kills the script on them.
set -eo pipefail

KUTUM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# One version for the driver, the firmware, the runtime and the Python
# bindings. They must match exactly; the doctor fails a machine where they do not.
HAILORT_V=4.24.0
# mavlink-router (srot-router.service): tag v4, this commit, with its MAVLink submodule.
MAVROUTER_COMMIT=42529d55b665e0a9a29e424e186f514c56c2e5b5
# Timers the vehicle never runs (the doctor reads the same list).
QUIET_TIMERS='fwupd-refresh.timer'
# Wi-Fi regulatory domain (ISO 3166). Bangladesh; change it where the vehicle goes.
KUTUM_WIFI_COUNTRY="${KUTUM_WIFI_COUNTRY:-BD}"
say() { printf '\n== %s\n' "$*"; }

# What `--system` returns is the doctor's verdict on the finished machine
# (issue #69): it used to swallow a FAIL and exit 0, so a machine that could
# not run the stack read as provisioned. $1 is the doctor's exit code, $2 the
# steps that only take effect on a reboot. A FAIL before such a reboot may be
# one of them, so it gets its own code and an instruction, never a 0.
verdict() {
  if [ "$1" -eq 0 ]; then
    if [ -n "$2" ]; then echo "Kutum is ready. Reboot to apply:$2"
    else echo "Kutum is ready."; fi
    return 0
  fi
  if [ -n "$2" ]; then
    echo "The doctor FAILed, and this setup changed something that takes effect" \
         "on reboot:$2. Reboot, then run kutum/doctor.sh: a FAIL then is real." >&2
    return 3
  fi
  echo "The doctor FAILed: this machine cannot run the stack as it is." \
       "Fix each FAIL above and run setup again." >&2
  return 1
}

# =========================================================================== #
if [ "${1:-}" = "--system" ]; then
  [ "$(id -u)" -eq 0 ] || { echo "run as: sudo $0 --system" >&2; exit 2; }
  OWNER="${SUDO_USER:?run through sudo, so the vehicle user is known}"
  OWNER_HOME="$(getent passwd "$OWNER" | cut -d: -f6)"
  STAMP="$(date +%F)"

  say "1/8  apt: exactly what the package.xml files declare, plus operator tools"
  # A stale entry here is a package the vehicle installs and nothing imports.
  # mosh and tmux are off the mission path: a mission runs inside tmux over
  # mosh so a dropped tether never kills it (kutum/remote-access.md). ttyd
  # serves that tmux session to Batighor's Terminal panel; arati-up starts it.
  PKGS="ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-foxglove-bridge ros-jazzy-foxglove-msgs
        ros-jazzy-rosbag2-storage-mcap
        python3-numpy python3-opencv python3-pil python3-serial python3-yaml
        python3-colcon-common-extensions python3-rosdep
        libopenblas0-pthread mosh tmux ttyd wpasupplicant avahi-daemon meson ninja-build"
  MISSING=""
  # dpkg-query, not `dpkg -s`: a removed package that left its config files
  # behind ("deinstall ok config-files") passes `dpkg -s`, and wpasupplicant
  # stayed missing that way on 2026-11-07.
  for p in $PKGS; do
    [ "$(dpkg-query -W -f='${Status}' "$p" 2>/dev/null)" = "install ok installed" ] \
      || MISSING="$MISSING $p"
  done
  if [ -n "$MISSING" ]; then apt-get install -y -q $MISSING
  else echo "  all present"; fi
  # rosdep reads the package.xml files, so it is the check that they are
  # complete (test_package_xml_declares_imports.py keeps them so). The doctor
  # runs `rosdep check`; it needs the index initialised once.
  [ -e /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
  sudo -u "$OWNER" -H rosdep update -q

  # brltty claims every CH340 (1a86:7523) as a braille display and holds it
  # through usbfs, so the SROT board never gets a /dev/ttyUSB* node (E5).
  if [ "$(dpkg-query -W -f='${Status}' brltty 2>/dev/null)" = "install ok installed" ]; then
    apt-get purge -y -q brltty
  fi
  # The package enables its own ttyd.service (login, on loopback, port 7681). It holds
  # the port arati-up serves the tmux session on, so Batighor's Terminal tab never
  # reached Kutum (found 2026-12-18).
  if systemctl is-enabled ttyd.service >/dev/null 2>&1; then
    systemctl disable --now ttyd.service
  fi
  id -nG "$OWNER" | tr ' ' '\n' | grep -qx dialout || usermod -aG dialout "$OWNER"

  say "2/8  sudo without a password for $OWNER"
  # The owner's decision (2026-11-07): this is a single-purpose compute module
  # on the vehicle's own network, and a password prompt in the middle of a
  # pool session costs more than it protects. Delete the file to undo it.
  rule="/etc/sudoers.d/90-kutum-$OWNER"
  echo "$OWNER ALL=(ALL) NOPASSWD: ALL" > "$rule.tmp"
  chmod 0440 "$rule.tmp"
  if visudo -cf "$rule.tmp" >/dev/null; then mv "$rule.tmp" "$rule"; echo "  $rule"
  else rm -f "$rule.tmp"; echo "  visudo refused the rule; nothing changed" >&2; exit 1; fi

  say "3/8  the Hailo-8: driver, firmware, runtime ($HAILORT_V, from source)"
  # All three come from Hailo's public repositories, so a replacement Pi
  # needs no Developer Zone login. This is how the current vehicle was built
  # (by hand, 2026-08-28); as one script it has not yet run on a fresh card.
  as_owner() { sudo -u "$OWNER" -H "$@"; }
  if ! dkms status "hailo_pci/$HAILORT_V" -k "$(uname -r)" 2>/dev/null | grep -q installed; then
    apt-get install -y -q build-essential cmake git dkms wget "linux-headers-$(uname -r)"
    [ -d "$OWNER_HOME/hailort_drivers" ] || as_owner git clone --depth 1 -b "v$HAILORT_V" \
        https://github.com/hailo-ai/hailort-drivers.git "$OWNER_HOME/hailort_drivers"
    make -C "$OWNER_HOME/hailort_drivers/linux/pcie" install_dkms
    (cd "$OWNER_HOME/hailort_drivers" && as_owner ./download_firmware.sh)
    install -D -m 0644 "$OWNER_HOME/hailort_drivers/hailo8_fw.$HAILORT_V.bin" \
        /lib/firmware/hailo/hailo8_fw.bin
    modprobe hailo_pci
  else echo "  driver hailo_pci $HAILORT_V present for $(uname -r)"; fi
  # Built WITH the service (measured-bars 80): the packaged library leaves
  # its client out, and then `multi_process_service` raises in every process.
  # A library built before this line has no `hailort_service` beside it, so
  # the check below rebuilds it.
  if [ "$(hailortcli --version 2>/dev/null | grep -oE '[0-9]+\.[0-9]+\.[0-9]+' | head -1)" != "$HAILORT_V" ] \
     || [ ! -x /usr/local/bin/hailort_service ]; then
    [ -d "$OWNER_HOME/hailort_src" ] || as_owner git clone --depth 1 -b "v$HAILORT_V" \
        https://github.com/hailo-ai/hailort.git "$OWNER_HOME/hailort_src"
    # -j2: a 4 GB Pi runs out of memory at -j4.
    as_owner cmake -S "$OWNER_HOME/hailort_src" -B "$OWNER_HOME/hailort_src/build" \
        -DCMAKE_BUILD_TYPE=Release -DHAILO_BUILD_SERVICE=1
    as_owner cmake --build "$OWNER_HOME/hailort_src/build" -j2
    cmake --install "$OWNER_HOME/hailort_src/build"
    ldconfig
  else echo "  HailoRT $HAILORT_V present"; fi

  # The board's MAVLink router: shares its one serial port between the
  # manager, the operator tools and Bondor (kutum/system/mavlink-router/).
  # Not packaged for Ubuntu, so built from source at a pinned commit.
  if ! /usr/local/bin/mavlink-routerd --version 2>/dev/null | grep -q 'version v4'; then
    src="$OWNER_HOME/arati/vendor/mavlink-router-v4"
    [ -d "$src/.git" ] || as_owner git clone -q --branch v4 --recurse-submodules \
        https://github.com/mavlink-router/mavlink-router.git "$src"
    [ "$(git -C "$src" rev-parse HEAD)" = "$MAVROUTER_COMMIT" ] \
      || { echo "mavlink-router at $src is not $MAVROUTER_COMMIT" >&2; exit 1; }
    as_owner meson setup --wipe "$src/build" "$src" --buildtype=release -Dsystemdsystemunitdir=no
    as_owner ninja -C "$src/build" src/mavlink-routerd
    install -m 0755 "$src/build/src/mavlink-routerd" /usr/local/bin/
  else echo "  mavlink-router v4 present"; fi

  say "4/8  kutum/system/ -> the machine"
  install -m 0644 "$KUTUM/system/udev/99-arati-cameras.rules" /etc/udev/rules.d/
  install -m 0644 "$KUTUM/system/udev/99-srot.rules"           /etc/udev/rules.d/
  install -m 0644 "$KUTUM/system/udev/51-hailo-udev.rules"     /etc/udev/rules.d/
  install -m 0755 "$KUTUM/system/systemd/set-cpu-performance"  /usr/local/sbin/
  install -m 0644 "$KUTUM/system/systemd/cpu-performance.service" /etc/systemd/system/
  # The manager asks for a realtime priority (measured-bars 76); this permits it.
  install -m 0644 "$KUTUM/system/limits/99-arati-realtime.conf" /etc/security/limits.d/
  udevadm control --reload-rules
  udevadm trigger --subsystem-match=video4linux --subsystem-match=hailo_chardev --subsystem-match=tty
  systemctl daemon-reload
  systemctl enable --now cpu-performance.service
  # HailoRT's own install drops a unit that points at /usr/bin; ours replaces it.
  rm -f /usr/local/lib/systemd/system/hailort.service /lib/systemd/system/hailort.service
  # It runs as its own user (#67); the operator joins its group to reach the
  # socket, which takes effect at the next login.
  id -u hailort >/dev/null 2>&1 \
    || useradd --system --user-group --no-create-home --shell /usr/sbin/nologin hailort
  id -nG "$OWNER" | grep -qw hailort || usermod -aG hailort "$OWNER"
  install -m 0644 "$KUTUM/system/systemd/hailort.service" /etc/systemd/system/
  systemctl daemon-reload
  systemctl enable --now hailort.service
  # The board's router starts when /dev/srot appears (99-srot.rules, any USB
  # port) and stops when it goes.
  id -u srot-router >/dev/null 2>&1 \
    || useradd --system --user-group --no-create-home --shell /usr/sbin/nologin srot-router
  usermod -aG dialout srot-router
  install -d -m 0755 /etc/mavlink-router
  install -m 0644 "$KUTUM/system/mavlink-router/main.conf" /etc/mavlink-router/
  install -m 0755 "$KUTUM/system/systemd/srot-router-hold" /usr/local/sbin/
  install -m 0644 "$KUTUM/system/systemd/srot-router.service" /etc/systemd/system/
  systemctl daemon-reload
  systemctl enable srot-router.service
  [ -e /dev/srot ] && systemctl restart srot-router.service

  say "5/8  units that start a program that no longer exists"
  # hailo-web.service (a model switcher from before this repo) pointed into
  # ~/hailo, which is gone: it failed with 203/EXEC and was restarted every
  # 3 s for ever, and its ExecStop kills whatever holds /dev/video0 and
  # /dev/hailo0. Disabled and moved aside, not deleted.
  for unit in /etc/systemd/system/*.service; do
    # Only unit files written here. The rest are symlinks into /usr/lib --
    # aliases, some dangling once their package is removed -- and reading a
    # dangling one under `set -e` stopped this script on 2026-11-07.
    [ -f "$unit" ] && [ ! -L "$unit" ] || continue
    exe="$(sed -n 's/^ExecStart=-\{0,1\}\([^ ]*\).*/\1/p' "$unit" | head -1)"
    case "$exe" in
      "$OWNER_HOME"/*)
        if [ ! -e "$exe" ]; then
          name="$(basename "$unit")"
          echo "  $name starts $exe, which does not exist: disabling"
          systemctl disable --now "$name" || true
          mkdir -p "$OWNER_HOME/attic/$STAMP/systemd"
          mv "$unit" "$OWNER_HOME/attic/$STAMP/systemd/"
          chown -R "$OWNER:$OWNER" "$OWNER_HOME/attic/$STAMP"
        fi ;;
    esac
  done
  systemctl daemon-reload
  systemctl reset-failed
  # A firmware check that polls the internet has no place mid-run on a 4-core
  # vehicle at ~88 % busy: fwupd took 46 % of a core a minute after this timer
  # fired on the bench (bead 0yp). Masked, not removed; `unmask` restores it.
  for unit in $QUIET_TIMERS; do
    systemctl mask --now "$unit" >/dev/null 2>&1 || true
  done

  say "6/8  network: Wi-Fi on boot, and kutum.local on every interface"
  # The name avahi publishes is the hostname. cloud-init would put back the
  # one the card was imaged with at the next boot, so it is told to keep this
  # one; avahi reads the hostname only when it starts, so it is restarted.
  install -m 0644 "$KUTUM/system/cloud/99-kutum-hostname.cfg" /etc/cloud/cloud.cfg.d/
  # The card's seed is what a fresh card's first boot reads, so it names kutum
  # too. A card already booted keeps cloud-init's cached copy, which still
  # adds the imaged name to the 127.0.1.1 line of /etc/hosts at every boot: a
  # local alias only the Pi resolves, left because clearing the cache
  # (`cloud-init clean`) also makes new ssh host keys (2026-11-18).
  seed=/boot/firmware/user-data
  if [ -f "$seed" ] && grep -q '^hostname: ' "$seed" && ! grep -q '^hostname: kutum$' "$seed"; then
    mkdir -p "$OWNER_HOME/attic/$STAMP" && cp -a "$seed" "$OWNER_HOME/attic/$STAMP/user-data"
    sed -i 's/^hostname: .*/hostname: kutum/' "$seed"
  fi
  if [ "$(hostname)" != kutum ]; then
    sed -i 's/^127\.0\.1\.1 .*/127.0.1.1 kutum kutum/' /etc/hosts
    grep -q '^127\.0\.1\.1 ' /etc/hosts || echo '127.0.1.1 kutum kutum' >> /etc/hosts
    hostnamectl set-hostname kutum
    systemctl restart avahi-daemon
  fi
  # Ethernet stays as cloud-init wrote it (DHCP); 60-kutum-eth.yaml keeps a
  # lapsed lease's address and adds a link-local one, so a cable straight to a laptop with no DHCP server
  # still answers on kutum.local. A laptop sharing its internet over that
  # cable (NetworkManager: IPv4 "Shared to other computers") hands out an
  # address by DHCP, and the Pi takes it like any router's; it also holds
  # 10.42.0.2 fixed, so that cable works when the laptop's DHCP does not.
  install -m 0600 "$KUTUM/system/netplan/60-kutum-eth.yaml" /etc/netplan/
  # The Wi-Fi password is typed here, by whoever runs this, and lands only in
  # /etc/netplan (mode 0600) -- never in the repo. Rerun to change networks.
  wifi=/etc/netplan/61-kutum-wifi.yaml
  if [ ! -f "$wifi" ] && [ -t 0 ]; then
    read -r -p "  Wi-Fi network to join on boot (empty: skip): " ssid
    if [ -n "$ssid" ]; then
      read -r -s -p "  password for $ssid: " psk; echo
      umask 077
      printf '%s\0%s\0%s\0' "$KUTUM_WIFI_COUNTRY" "$ssid" "$psk" \
        | python3 "$KUTUM/netplan_wifi.py" "$wifi"
      umask 022
      unset psk
    fi
  fi
  rfkill unblock wifi 2>/dev/null || true
  netplan generate
  # apply re-reads every interface; on eth0 that can drop this ssh session
  # for a second or two. It comes back on the same address.
  REBOOT=""
  netplan apply || { echo "  netplan apply failed: the change takes effect on reboot"
                     REBOOT="$REBOOT netplan"; }
  # Ethernet and Wi-Fi on one router: each interface answers for its own
  # address and replies by its own route, or traffic to the Wi-Fi address is
  # answered through Ethernet and lost (2026-11-12). The hook runs whenever an
  # interface gets an address, so DHCP is followed.
  install -m 0644 "$KUTUM/system/sysctl/60-kutum-multihome.conf" /etc/sysctl.d/
  sysctl -q --load /etc/sysctl.d/60-kutum-multihome.conf
  install -m 0755 "$KUTUM/system/networkd-dispatcher/50-kutum-source-routes" \
    /etc/networkd-dispatcher/routable.d/
  systemctl enable --now networkd-dispatcher
  # The dispatcher misses an address that moves while its interface stays
  # routable (a DHCP renewal, 2026-11-23); the timer re-runs the hook, which
  # changes nothing when the routes are already right.
  install -m 0644 "$KUTUM/system/systemd/kutum-source-routes.service" /etc/systemd/system/
  install -m 0644 "$KUTUM/system/systemd/kutum-source-routes.timer" /etc/systemd/system/
  systemctl daemon-reload
  systemctl enable --now kutum-source-routes.timer
  /etc/networkd-dispatcher/routable.d/50-kutum-source-routes --all
  systemctl enable --now avahi-daemon
  # The login banner (kutum/system/motd/01-kutum). Ubuntu's generic header,
  # help links, landscape sysinfo and news are made non-executable, not
  # deleted; its update, reboot and fsck notices stay.
  install -m 0755 "$KUTUM/system/motd/01-kutum" /etc/update-motd.d/
  for m in 00-header 10-help-text 50-landscape-sysinfo 50-motd-news; do
    [ -e "/etc/update-motd.d/$m" ] && chmod -x "/etc/update-motd.d/$m"
  done

  say "7/8  boot settings: the RTC battery, and the ARM clock"
  # The Pi 5's clock keeps time through a power-off only on its battery, and
  # the firmware leaves charging off. The official RTC battery (a rechargeable
  # ML-2020) is charged at 3.0 V, Raspberry Pi's documented value. Do NOT
  # leave this on with a non-rechargeable cell. Takes effect on the next boot.
  cfg=/boot/firmware/config.txt
  if ! grep -q '^dtparam=rtc_bbat_vchg=' "$cfg"; then
    printf '\n# kutum: charge the RTC battery (rechargeable ML-2020 only)\ndtparam=rtc_bbat_vchg=3000000\n' >> "$cfg"
    echo "  charging enabled in $cfg; reboot to apply"
    REBOOT="$REBOOT rtc-charging"
  else echo "  already set: $(grep '^dtparam=rtc_bbat_vchg=' "$cfg")"; fi

  # The ARM clock: 2.8 GHz in place of the stock 2.4. Measured for 20 minutes
  # at each on the open bench with the fan as fitted: +18.2 % CPU work, +13.8 %
  # Hailo rate, 67.5 C at the hottest, never throttled (measured-bars 82). The
  # sealed hull is hotter and has not been run; if it throttles there, the
  # firmware slows the cores by itself and the doctor and the health board
  # both say so. To go back: delete the two lines and reboot.
  if ! grep -q '^arm_freq=' "$cfg"; then
    printf '\n# kutum: ARM clock (measured-bars 82); delete both lines to return to stock\n[all]\narm_freq=2800\nover_voltage_delta=50000\n' >> "$cfg"
    echo "  arm_freq=2800 written to $cfg; reboot to apply"
    REBOOT="$REBOOT arm-clock"
  else echo "  already set: $(grep '^arm_freq=' "$cfg")"; fi

  say "8/8  the user half, as $OWNER"
  sudo -u "$OWNER" -H bash "$KUTUM/setup.sh"
  rc=0
  sudo -u "$OWNER" -H bash "$KUTUM/doctor.sh" || rc=$?
  verdict "$rc" "$REBOOT"
  exit $?
fi

# =========================================================================== #
[ "$(id -u)" -ne 0 ] || { echo "the user half runs as the vehicle user, not root" >&2; exit 2; }

say "1/6  Python: undo the two traps that break the system cv2 (E1, E2)"
# Noble ships numpy 1.26.4 and a cv2 4.6.0 that is built
# against numpy 1. A pip numpy>=2 or a pip opencv-python in ~/.local shadows
# them and every vision node dies with "_ARRAY_API not found".
python3 -m pip uninstall -y -q --break-system-packages numpy opencv-python \
        opencv-python-headless 2>/dev/null || true

say "2/6  Python: the vision dependencies, pinned (kutum/requirements.txt)"
# --no-deps on the two that hard-require opencv-python, which would re-shadow
# the system cv2. supervision 0.30 needs numpy 2; trackers 2.5.0 on PyPI ships
# no code (E3).
python3 -m pip install -q --user --break-system-packages \
        -c "$KUTUM/constraints.txt" -r "$KUTUM/requirements.txt"
python3 -m pip install -q --user --break-system-packages --no-deps \
        'supervision==0.26.1' 'trackers==2.4.0'

say "3/6  HailoRT Python bindings (not on PyPI: built from source)"
if [ "$(python3 -c 'import hailo_platform; print(hailo_platform.__version__)' 2>/dev/null)" != "$HAILORT_V" ]; then
  # The wheel is behind a Hailo Developer Zone login, so build it from the
  # same tree the runtime came from (--system step 2). -DHAILO_BUILD_PYBIND
  # on the top-level cmake does nothing: the bindings have their own setup.py.
  command -v hailortcli >/dev/null || { echo "no HailoRT: run sudo $0 --system first" >&2; exit 1; }
  [ -d ~/hailort_src ] || git clone --depth 1 -b "v$HAILORT_V" \
      https://github.com/hailo-ai/hailort.git ~/hailort_src
  (cd ~/hailort_src/hailort/libhailort/bindings/python/platform \
      && python3 -m pip install --user --break-system-packages --no-build-isolation .)
fi

say "4/6  Every shell sources kutum/env.sh"
# The login shell is zsh, and ROS ships a setup file per shell; ~/.zshrc used to
# source nothing, so every ssh terminal started without ROS. Lines that source
# a retired workspace or ~/pi_env.sh are commented out, not deleted.
line='[ -f ~/arati_ws/kutum/env.sh ] && source ~/arati_ws/kutum/env.sh   # kutum'
for rc in ~/.zshrc ~/.bashrc; do
  [ -f "$rc" ] || continue
  sed -i -E 's@^([^#].*(duburi_ws|pi_env\.sh|/opt/ros/jazzy/setup\.bash|arati_ws/install/setup\.bash).*)$@# replaced by kutum/env.sh: \1@' "$rc"
  grep -qF 'arati_ws/kutum/env.sh' "$rc" || printf '\n%s\n' "$line" >> "$rc"
done
mkdir -p ~/.hailo/hailort

say "5/6  Batighor: the Lichtblick web build the operators' browsers load"
# The pinned release, checked against its hash (src/arati_batighor/LICHTBLICK.json),
# into ~/.arati/batighor/web/. Run from the source tree: this half can come
# before the workspace is built.
PYTHONPATH="$KUTUM/../src/arati_batighor${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m arati_batighor.fetch \
  || echo "  WARNING: Lichtblick not installed; batighor:=true will say so. Retry with network."

say "6/6  The deck: ~/arati/deck, where the operator looks on the day"
# The vehicle's settings and the venue's course files, in one visible folder
# beside the releases. ~/.arati stays, as a link to it, because every node
# reads that path; nothing moves twice.
#   ~/arati/deck/bringup.yaml           the vehicle and the run (course: names the venue)
#   ~/arati/deck/courses/<venue>.yaml   the venue: pool, floor, depth floor, props
#   ~/arati/deck/missions/<name>.py     the operator's own missions (mission --new)
deck="$HOME/arati/deck"
mkdir -p "$HOME/arati"
if [ -d "$HOME/.arati" ] && [ ! -L "$HOME/.arati" ]; then
  if [ -e "$deck" ]; then
    echo "  WARNING: both ~/.arati and $deck exist; left as they are. Merge by hand,"
    echo "           then: rm -r ~/.arati && ln -s arati/deck ~/.arati"
  else
    mv "$HOME/.arati" "$deck" && ln -s arati/deck "$HOME/.arati"
    echo "  ~/.arati moved to $deck (a link stays at ~/.arati)"
  fi
elif [ ! -e "$HOME/.arati" ]; then
  mkdir -p "$deck" && ln -s arati/deck "$HOME/.arati"
fi
mkdir -p "$deck/courses" "$deck/missions"
[ -f "$deck/README.txt" ] || cp "$KUTUM/deck-README.txt" "$deck/README.txt"
# A starter deck, only where there is none: it names the blank pool course, so
# bringup_check and every mission start say exactly what is still unmeasured.
# An existing file is never touched.
if [ ! -f "$deck/bringup.yaml" ]; then
  cp "$KUTUM/deck-bringup.yaml" "$deck/bringup.yaml"
  echo "  wrote $deck/bringup.yaml (course: pool)"
fi
if [ ! -f "$deck/courses/pool.yaml" ]; then
  cp "$KUTUM/../src/arati_localization/arati_localization/courses/pool.yaml" "$deck/courses/pool.yaml"
  echo "  wrote $deck/courses/pool.yaml (blank: survey it at the pool)"
fi
echo "  deck: $deck ($(ls "$deck/courses" | wc -l) course files)"

echo
echo "User half done. On a fresh machine the machine half comes first:"
echo "    sudo $KUTUM/setup.sh --system     (it runs this half too)"
