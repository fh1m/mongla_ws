# kutum/

Kutum is the vehicle's compute module: a Raspberry Pi 5 with a Hailo-8 AI HAT+, Ubuntu
24.04 and ROS 2 Jazzy. This folder is that machine, as files. Why it exists, what is on it
and how it is laid out:
[the Kutum chapter](../.claude/context/kutum/README.md).

![Kutum, layer by layer](../docs/imgs/readme/kutum-stack.webp)

## The files

```
kutum/
  setup.sh            make a Pi into Kutum            (--system: the machine; plain: your account)
  deploy.sh           put this tree on it, build, gate   (run from the dev box)
  release.sh          releases on the vehicle: build, switch, roll back (deploy.sh drives it)
  release_manifest.py what a release is: commit, models, calibration, packages
  armed_probe.py      is the board armed? read-only; deploy refuses if it cannot tell
  doctor.sh           is it still Kutum?                 (read-only, exits 1 on FAIL)
  backup.sh           pull what only the vehicle has     (run from the dev box)
  find.py             find Kutum on any network; ssh's ProxyCommand (run from the dev box)
  ssh_config          `ssh kutum` / `sftp kutum` from anywhere, kept connected (install once)
  deck-README.txt     copied to ~/arati/deck/README.txt: what the deck holds
  env.sh              what every terminal on the vehicle sources
  requirements.txt    the pip packages, pinned to what runs on the vehicle
  constraints.txt     numpy < 2, applied to every pip install
  system/
    udev/99-arati-cameras.rules   stable camera names by camera MODEL today (ID_MODEL);
                                   by USB port (ID_PATH, commented out) once two
                                   identical cameras are fitted
    udev/51-hailo-udev.rules       /dev/hailo0 readable without root
    udev/99-srot.rules             the SROT board is /dev/srot on any USB port, its Pico
                                   /dev/srot_pico; ModemManager ignores both;
                                   the link also starts srot-router.service
    mavlink-router/main.conf       the board's one port, shared: manager, tools, Bondor
    systemd/srot-router.service    runs the router while /dev/srot exists
    systemd/srot-router-hold       waits before it reopens an armed board's port
    systemd/cpu-performance.service + set-cpu-performance   CPU governor at boot
    netplan/60-kutum-eth.yaml      Ethernet: DHCP that keeps its address, plus a link-local fallback
```

## The network

Kutum answers as **`kutum.local`** on every interface (avahi), so the address
never matters:

| Link | How it gets an address |
|---|---|
| Ethernet to a router | DHCP |
| Ethernet straight to a laptop sharing its internet | always **10.42.0.2**, fixed, plus DHCP from the laptop when it answers. On a NetworkManager laptop: `nmcli connection modify "<wired connection>" ipv4.method shared`, then reconnect; `ssh fh1m@10.42.0.2` works even when the laptop's DHCP does not |
| Ethernet straight to a laptop, no sharing | a link-local address (169.254.x.x); `kutum.local` still resolves |
| Wi-Fi | joins the network `setup.sh --system` asked for, on every boot when it is in range |

The Wi-Fi password is typed into `setup.sh --system` by whoever runs it and
lives only in `/etc/netplan/61-kutum-wifi.yaml` (root, mode 0600). To change
networks: `sudo rm /etc/netplan/61-kutum-wifi.yaml`, then rerun
`sudo ~/arati_ws/kutum/setup.sh --system`.

**Ethernet and Wi-Fi on one router.** Each gets its own address on the same
network, and the main routing table sends everything for that network out of
Ethernet. Without help, a reply to the Wi-Fi address leaves by Ethernet and is
lost: the Pi answers ARP and nothing else, and `ssh kutum.local` times out
while the vehicle is up. `setup.sh --system` installs the fix, and the doctor
fails without it:

- `system/networkd-dispatcher/50-kutum-source-routes` gives each interface a
  table and a rule, "from my address, use my table", rerun by
  `networkd-dispatcher` whenever an interface comes up, and every 30 s by
  `kutum-source-routes.timer`: a DHCP renewal that moves an address while the
  interface stays up is no state change, so the dispatcher never ran and the
  rule kept the old address (2026-11-23). The hook changes nothing when the
  routes are already right;
- `system/sysctl/60-kutum-multihome.conf` makes each interface answer ARP for
  its own address only.

**When `kutum.local` does not resolve.** A router that drops multicast toward
Wi-Fi clients breaks every `.local` name for a laptop on its Wi-Fi. The bench
router does: Kutum answered each query on both interfaces, and none of the
answers reached the laptop (captured on both ends, 2026-11-18). The link-local
IPv6 address needs no router, DHCP or mDNS, and is fixed by the network card,
so it works on any network the two share. On this Pi it is
`fe80::2ecf:67ff:fe01:a84a` (Ethernet) and `fe80::2ecf:67ff:fe01:a84b`
(Wi-Fi); another Pi's comes from its MAC. Name the laptop's own interface on
that network:

```bash
ssh -o HostKeyAlias=kutum.local fh1m@fe80::2ecf:67ff:fe01:a84b%wlan0
ip -br addr     # on Kutum: its IPv4 addresses, for everything else
```

**`ssh kutum`, from anywhere, without remembering an address.** The
dev container cannot resolve `kutum.local` even where the host can. Its
nss-mdns needs the avahi daemon's socket, and the host's
`/run/avahi-daemon/socket` was missing while the daemon ran (2026-11-21).
Multicast answers do not reach this Wi-Fi either, by IPv4 or IPv6. So no
script depends on the name. `find.py` tries the last address that worked,
then mDNS, then the resolver, then a sweep of the LAN's port 22 for Kutum's
MAC (one per line in `~/.config/arati/kutum.macs`, on the dev box: not in
git). It takes 55 ms when the cached address still works and about 7 s after
a new DHCP lease. `ssh_config` makes it ssh's ProxyCommand and keeps one
connection open for every later ssh, rsync and sftp. Measured over this
Wi-Fi: the first login 0.87 s, every later one 13 ms, 20 MB by rsync or
sftp in 1.9 s. Install it once per machine (the header of `ssh_config` has
the three lines), then:

```bash
ssh kutum                          # a shell; the key, no password
sftp kutum                         # or sftp://kutum/ in a file manager
rsync -a runs/ kutum:arati_runs/  # files, fast
kutum/deploy.sh kutum              # every script takes the alias
python3 kutum/find.py --all        # where it is, and how it was found
```

**Tailscale is the first path.** Kutum is on the owner's tailnet with
Tailscale SSH on (2026-11-21), so `kutum` resolves through MagicDNS on any
network both machines reach: a venue's Wi-Fi, a phone hotspot, a cable.
Measured from the dev container: a login in 85 ms with no password, and the
same host key as the LAN path, so one alias serves both. `find.py` tries the
tailnet first and the LAN probes only when it is down. No password on the LAN
path either: `ssh-copy-id kutum` once from each machine.

If the ssh hangs rather than refuses, rerun the reply-route hook from there:
`sudo /etc/networkd-dispatcher/routable.d/50-kutum-source-routes --all`.

**The name is kutum**, set by `setup.sh --system`, and the doctor fails any
other. A laptop that knew the Pi by its imaged name asks once to accept the
host key under `kutum.local`; it is the same key (compare
`ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` on the Pi).

**The login banner** is `system/motd/01-kutum`: the Arati mark, the release, the CPU clock and
temperature, the Hailo (or that the deck says it is out on purpose), the board's port, whether
the stack runs, and the first commands, in the site's colours (`NO_COLOR=1` for plain). Read
from files so a login never waits on ROS.

## The board, shared: srot-router and Bondor

`srot-router.service` runs [mavlink-router](https://github.com/mavlink-router/mavlink-router)
(v4, built from a pinned commit by `setup.sh --system`) whenever the board is
plugged in: udev starts it when `/dev/srot` appears and systemd stops it when the
link goes, so nobody has to log in. It is the only process that opens the
board's serial port, and it keeps it open. Every open of that port resets the
board (`arati_control/fc/port_guard.py`), so with the router up a manager
restart or a `bringup_check` no longer reboots the flight controller.

If the router itself dies while the board is armed, it does not come straight back: its first
act would be to reset the board under water. `srot-router-hold` waits until 60 s after the last
armed heartbeat, and in that time the board hears nobody, surfaces and disarms by itself. The
journal says so. A USB drop is not a dead router and is not waited for. The manager supplies the
armed state (`/dev/shm/arati_board_armed`), so a board armed from Bondor with no manager running
is not covered. To start at once: `rm /dev/shm/arati_board_armed`.

| who | endpoint | how it is chosen |
|---|---|---|
| the manager | `udpin:127.0.0.1:14551` | automatic while the router runs (`connection_config.router_active`) |
| `connect`, `bringup_check`, the deploy's armed probe | `tcp:127.0.0.1:5760`, any number at once | automatic, the same check |
| **Bondor** | TCP, host `10.42.0.2`, port `5760` | its default since srot-ground-station #46; host and port are remembered |
| Bondor, the old way | UDP, host `10.42.0.2`, port `14550` | *Direct UDP*; one client only |
| any other laptop tool (pymavlink scripts, a second ground station) | `tcp:kutum.local:5760` (or `tcp:10.42.0.2:5760`), any number at once | the same TCP server as the Kutum tools; it listens on every interface |

Every TCP client gets the whole stream: two at once received the same 59
attitude samples with no gap between their sets (2026-12-14). The UDP endpoint
does not work that way. It learns one client from its first packet, and
two clients on it split the stream between them: measured
2026-12-13, a test script got 18 of 30 heartbeats while Bondor ran beside it.
One UDP client only; everything else goes over TCP 5760.
Bondor gets the whole stream and may send anything, including parameter writes
and arming, alongside a running manager: one operator commands at a time.

```bash
systemctl status srot-router              # running? which endpoints opened?
journalctl -u srot-router -n 20
ros2 run arati_manager connect           # reads through the router while it runs
```

A process given `/dev/srot` explicitly (`--path`, `mav_device:=`) still opens the
port and resets the board under the router. Do not.

## The clock

The Pi 5 has a real-time clock; the official RTC battery keeps it running
through a power-off, so a vehicle booted at a pool with no network still knows
the date. `setup.sh --system` turns on the battery's trickle charge
(`dtparam=rtc_bbat_vchg=3000000` in `/boot/firmware/config.txt`; rechargeable
ML-2020 cells only). The doctor reads the charge setting, the cell's own
voltage (`vcgencmd pmic_read_adc BATT_V`; below 2.5 V is a WARNING), whether the
RTC agrees with the system clock, and whether network time has synchronised
since boot. Timing measured on Kutum, and why it stays on `systemd-timesyncd`:
measured-bars §68.

## The processor's speed

`setup.sh --system` also sets the cores to 2.8 GHz (`arm_freq=2800` and
`over_voltage_delta=50000` in the same file; stock is 2.4). Measured on the
open bench for 20 minutes at each: 18.2 % more CPU work and 13.8 % more Hailo
rate under full load, 67.5 C at the hottest, never throttled (measured-bars
§82). The sealed hull has not been run at this clock. The doctor reports the
clock and warns on any throttle flag since boot; to go back to stock, delete
the two lines and reboot.

## Every day

```bash
kutum/deploy.sh fh1m@kutum.local               # after any change: sync, doctor, build, gate
kutum/deploy.sh fh1m@kutum.local --check-only  # the doctor, nothing changed
kutum/deploy.sh fh1m@kutum.local --list        # the releases on the vehicle
kutum/deploy.sh fh1m@kutum.local --rollback    # back to the release before this one
kutum/backup.sh fh1m@kutum.local               # after anything is made on the vehicle
kutum/backup.sh fh1m@kutum.local --runs        # ... and the runs and footage (gigabytes)
ssh fh1m@kutum.local bash -s < kutum/doctor.sh # the doctor, from here
```

**A Python pin is not deployed, it is installed.** `deploy.sh` copies, builds and gates; it
never installs `kutum/requirements.txt`, which `setup.sh` installs into `~/.local`, shared by
every release. So the doctor compares each pin with what is installed and fails a release
whose pins the machine does not have, before the switch. After a pin changes, run the user
half on the vehicle from the new tree (`kutum/setup.sh`, no sudo), then deploy.

**The SD card is a working space, the dev box is the store.** The doctor fails below 5 GB
free. Bags, clips and footage go to the dev box (`backup.sh --runs` copies them, pull-only
and additive). Before removing a copied folder from the vehicle, check that nothing differs:
`rsync -an --checksum --itemize-changes -e ssh fh1m@kutum.local:~/<folder> ~/kutum-backup/kutum/`
must print nothing. When a run needs one again, send that folder alone
(`rsync -a ~/kutum-backup/kutum/<folder> fh1m@kutum.local:~/`) and remove it the same way when
the work is done. Never put data inside a release: it vanishes with the release.

On the vehicle, every shell already has ROS and the workspace (`env.sh`), so:

```bash
~/arati_ws/kutum/doctor.sh
ros2 run arati_manager bringup_check
```

### Releases

Every deploy is a new release, `~/arati/releases/<commit>-<time>/`, and `~/arati_ws` is
a symlink to the active one, so every path and habit keeps working. In order, a deploy:

1. **refuses before it writes anything** if a manager, a launch, a mission or the planner
   is running, or if the board says ARMED, or if a board is attached and cannot be read.
   Stop the stack with Ctrl-C, so it disarms, and rerun;
2. stages the new tree beside the live one (unchanged files are hard links, so a release
   costs what changed), runs the doctor from it, and builds it from clean in place;
3. switches only if the build succeeded, with one rename. A failed build, a cut tether or
   a doctor FAIL leaves the active release exactly as it was;
4. writes `release.json` (the commit, the firmware floor the code demands, every model
   and calibration by hash, the hull geometry, the apt and pip versions under it), keeps
   the five newest releases, and records the gate's verdict in the manifest;
5. cuts a GitHub release, `vehicle-<date>-<commit>`, with that `release.json` attached
   (`cut_release.sh`), but only when the gate passed, the tree was clean and the commit
   is on `main`. Otherwise it prints why and skips it; a missing release never fails a
   deploy, and a gate pass is a bench verdict, not a water test.

`--rollback` goes back to the previous release after the same safety checks, and again
goes forward. The first deploy keeps the old plain workspace as `legacy-<time>`; it is
never pruned and never a rollback target, because its `install/` was built at the old path.
On the vehicle, `bash ~/arati_ws/kutum/release.sh list` shows them all.

A release is never edited in place. A model or a calibration copied into one vanishes
with it: put it in the dev box's tree and deploy again.

The doctor's three words: `ok` as declared, `WARNING` runs but worse than declared,
`FAIL` the stack cannot run here. Deploy stops on a FAIL and builds through a WARNING.

## When Kutum burns

The repo rebuilds everything except what was made on the vehicle, and `backup.sh` keeps
that. From a blank SD card to a gated vehicle:

1. **Flash** Ubuntu Server 24.04 LTS (64-bit) for the Raspberry Pi with Raspberry Pi
   Imager. In its settings: hostname `kutum` (the name `setup.sh` also sets, so the card
   answers as `kutum.local` from its first boot), user `fh1m`, your SSH public key.
2. **Seat the AI HAT+** and its PCIe ribbon. Boot on Ethernet, then
   `ssh fh1m@kutum.local`.
3. **Install ROS 2 Jazzy** `ros-base`, following the official
   [Ubuntu (deb packages) instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
4. From the dev box: `kutum/deploy.sh fh1m@kutum.local`. It stages the tree, then the
   doctor stops it, because there is no Hailo stack yet. That stop is expected, and it
   prints the staged path.
5. On the vehicle: `sudo ~/arati/releases/<staged>/kutum/setup.sh --system`, with the
   path the doctor printed (nothing is active yet, so `~/arati_ws` does not exist). This builds the Hailo
   driver, firmware and runtime from source (the runtime build is the long part), installs
   `system/`, gives `fh1m` passwordless sudo, runs the user half, and ends with the doctor.
   Its exit code is the doctor's verdict: `0` ready; `1` a FAIL, fix it and rerun; `3` a
   FAIL while a change waits for a reboot, so reboot and run `kutum/doctor.sh`, and a FAIL
   then is real. Log out and back in, so the `dialout` group applies.
6. From the dev box, put back what only the old vehicle had:
   `rsync -a --exclude .backed-up ~/kutum-backup/kutum/ fh1m@kutum.local:~/` (the folder
   is named after the host `backup.sh` was given; older backups are under `arati/`).
   The backup also holds the HailoRT and driver sources, vendored dependencies included.
   If the upstream tag is gone, copy `hailort_src` and `hailort_drivers` back before
   step 5: `setup.sh` builds from a folder that already exists instead of cloning.
7. From the dev box: `kutum/deploy.sh fh1m@kutum.local`. The detector models travel with
   the tree (they are untracked files in `src/arati_vision/models/`, so they come from
   the dev box's copy). It builds and runs `bringup_check`.
8. **Plug in the board**, into any USB port: `99-srot.rules` (installed in step 4) names
   it `/dev/srot` and starts the router. Keep other CH340 devices (an ESC flasher, a LoRa
   dongle) off Kutum: the board's CH340 has no serial number, so a second one would claim
   the same name.

`setup.sh --system` also initialises rosdep, and the doctor runs `rosdep check`
against the package.xml files, so a dependency the code imports and nothing
declares shows up before it is an ImportError.

**State:** steps 4, 6 and 7 RUN TODAY. Step 5 is the hand-built procedure of 2026-08-28
written as one script, and has not yet run on a blank card. When it does, note what broke
here.

## Security, on purpose

`setup.sh --system` writes `/etc/sudoers.d/90-kutum-fh1m` with `NOPASSWD: ALL`. Kutum is
a single-purpose machine on the vehicle's own network, and a password prompt in the middle
of a pool session costs more than it protects (the owner's call, 2026-11-07). Delete that
file to undo it. `deploy.sh` and `backup.sh` run ssh in `BatchMode`: they need a key
(`ssh-copy-id fh1m@kutum.local`, once) and never prompt for a password.

What each job actually needs (GitHub #67). Only provisioning and machine
maintenance use root; nothing on the mission path does.

| job | runs as | needs |
|---|---|---|
| provisioning (`setup.sh --system`) | root, through sudo | everything it installs |
| OS update, shutdown, a system file | root, through sudo | the operator's `NOPASSWD` |
| deploy, build (`deploy.sh`) | `fh1m`, over a key | the workspace; no sudo |
| ROS launch, mission, recording | `fh1m` | `dialout` for the board (setup adds it), the camera nodes, the Hailo node (udev makes it 0666) |
| model switching | `fh1m` | `~/models`; no sudo |
| doctor | `fh1m` | read-only; `sudo -n` only to compare the root-only netplan file |
| emergency stop | nobody | the board's kill switch, and Ctrl-C on the manager; no privilege on the path |

The one root unit Kutum installs, `cpu-performance.service`, is a oneshot that
sets the CPU governor and exits; it listens on nothing. A unit that listens on
the network (a future deck service) runs as its own user, never root, with
`NoNewPrivileges=`, `ProtectSystem=strict` and `PrivateTmp=`, so a compromised
service cannot reach the operator's sudo. `test_kutum.py` refuses a unit that
does not. The operator account keeps `NOPASSWD` (the owner's call, 2026-11-09).

Batighor (`batighor:=true`) listens on every interface with no login, and anyone
there drives the vehicle, tunes the detectors and switches the camera. That is
deliberate (the owner's call, 2026-11-09, GitHub #66): at the pool everyone on
the vehicle's network is the team, and any of them may need to act from any
device. The rules (a typed name for the log, two ticks to arm, a silent browser's
verb cancelled: `arati_batighor/crew.py`) do not keep anyone out. It is off unless
launched, and only `auv_manager_node` touches the board. Revisit this if
Batighor is ever served beyond the team's network.
