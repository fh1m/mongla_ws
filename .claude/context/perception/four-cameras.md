# Four cameras on Kutum: the DECXIN manuals, the wiring and the load

**2026-12-01.** The vehicle carries four USB cameras: two DECXIN AR0234 global-shutter
modules as the forward stereo pair, the GXVISION S1MO3 monochrome downward camera for
navigation (flow, tiles), and a Blue Robotics Low-Light colour camera looking down beside
it, streamed only when a task needs downward colour. With the SROT board that is five USB
devices against Kutum's four ports. The owner decided on a powered hub. This page is the
wiring that follows from that, what the vendor manuals say, and what is still unmeasured.

**State: BUILT, NEVER FLOWN.** Since 2026-12-03 the two DECXIN modules are on Kutum, named
by udev and measured (`measured-bars.md` section 116). Since 2026-12-09 the mono downward
camera has been there too, and all three were measured together (section 6). The colour camera and
the hub are not plugged in yet, so every number about them is still a vendor claim or
arithmetic. The stereo pair gets its trigger from its own controller, Durbin (section 7).

**The mono camera is the flow sensor and nothing else.** `dwn_detect` is `false` by default, which gives it to optical flow alone, decoded
to one channel, with no detector in its process; the reader accepts 8-bit `GREY` as well as
MJPG and YUYV, whichever the module grants (`measured-bars.md` section 118). Downward colour,
when a task needs it, is the Blue Robotics camera's job.

## 1. The manuals

The vendor sent two documents on request; they are not published anywhere. They are kept
out of this repository, because it is public and the documents are the vendor's, and live
beside the deck instead:

| file | what it is |
|---|---|
| `~/arati/datasheets/decxin/DECXIN-2M-2159V2-module-spec.pdf` | the module's sample approval sheet (10 pages, Chinese): sensor, lens, modes, power, drawing, inspection limits |
| `~/arati/datasheets/decxin/TPT_U20-AR0234-manual-V1.2.pdf` | the USB bridge board's operating manual (9 pages, Chinese): UVC controls, trigger modes, trigger timing, pinout |

Both are on the dev box and on Kutum, and `kutum/backup.sh` pulls `~/arati/datasheets`.
SHA-256: module sheet `05907758…be653`, bridge manual `df6e65fd…594da`.

### The module (DECXIN-2M-2159V2)

| item | value | note |
|---|---|---|
| sensor | onsemi AR0234, 1/2.6", 1920 x 1200, 3.0 um pixels, global shutter | |
| interface | **USB 2.0**, UVC | both documents agree; there is no USB 3 path |
| formats | MJPEG and YUYV | |
| MJPEG | 1920x1200, 1920x1080, 1600x1200, 1280x960, 1024x768 at 90 fps; 1280x720, 960x720, 800x600, 640x480, 320x240 at 120 fps | 1600x1200, 1024x768 and 960x720 only in the bridge manual |
| YUYV | 1920x1200, 1920x1080, 1600x1200, 1280x960 at 5 fps; 1024x768 at 10; 1280x720 at 10 or 15; 960x720 at 15; 800x600 at 20; 640x480 at 30; 320x240 at 90 | **1280x720 YUYV: 15 fps in the module sheet, 10 in the bridge manual** |
| lens | fixed focus, EFL 4.1 mm, F2.0, IR-cut, distortion under 1 %, M12 thread (written "M12*P0.2") | the pitch as written is unusual; check the lens before ordering spares |
| field of view (air) | H 71 deg, V 48 deg, D 80 deg | the drawing's table says D 90; H and V give D 80.1 by arithmetic, and 1920 x 3.0 um behind 4.1 mm gives H 70.2, so **80 is right and 90 is a typo**. **Only the 1920-wide modes see all of it**: 1280x720 is a centre crop (H 50.2) and 640x480 a scaled crop (H 38.7), measured on Kutum (`measured-bars.md` section 116) |
| field of view (water, flat port, computed) | H 51.7 deg, V 35.5 deg at the full sensor; H 37.1 at 1280x720 | Snell at n = 1.333; not measured |
| image | SNR 38 dB, dynamic range 71.4 dB, sensitivity 1.4 V/lux-s at 550 nm, minimum 0.5 lux | |
| power | 5 V from USB, **80 to 280 mA** | |
| size | 38 x 38 x 24 mm board, mounting holes 34 mm apart, lens barrel 16 mm diameter | drawing on page 5 |
| connector | 5-pin 1.25 mm pitch, vertical | the pinout is in the bridge manual |
| temperature | 0 to 70 C operating | |

### The bridge board (TPT-U20-AR0234): controls are repurposed

The bridge reuses standard UVC Processing Unit controls for things UVC has no control for.
A generic tool that sets "backlight compensation" or "hue" on this camera is changing the
trigger, not the picture:

| UVC control (V4L2 name) | what it does on this board |
|---|---|
| `backlight_compensation` | **trigger mode**: 0 free running at the mode's rate; 1 software trigger, frames at the rate set by `hue` (1 to 120 Hz); 2 **hardware trigger** from the connector; 3 command trigger, one frame per write of 100 to `hue`, nothing otherwise; 4 button trigger, one frame per rising edge |
| `hue` | the software-trigger rate (mode 1), or the single-frame command 100 (mode 3) |
| `sharpness` | with auto exposure off, the exposure time itself: bit 15 is the unit (0 microseconds, 1 milliseconds), bits 14 to 0 the value |
| `exposure_time_absolute` | with auto exposure off, one of 14 preset exposures (Linux values 1 to 10000; the table maps them to 0.025 to 500 ms, and its row for 312 reads 10 ms where the doubling pattern gives 6.4 ms: unconfirmed) |
| `gain` | sensor gain, with auto exposure off |
| zoom / pan / tilt | digital, not available at full resolution |

Settings survive power-off only if the stream is closed and reopened (or the cable replugged)
after they are set; cutting power straight after setting them loses them. So a profile that
depends on a stored setting must set it at every open, which `v4l2_mailbox` already does for
the controls it knows. `hue` is not among them yet (`v4l2_mailbox.CONTROLS`).

### The trigger, electrically

Connector pins: 1 and 2 reserved (3.3 V level), **3 trigger input (1.8 V level)**, **4 strobe
output (1.8 V level)**, 5 ground. Timing for hardware trigger mode:

- exposure (and the strobe) start **1.456 ms** after the trigger edge;
- the trigger pulse must be at least **3 ms** wide;
- the strobe is high for exactly the exposure time and comes from the sensor;
- exposure must be manual; the frame is read out when exposure ends;
- if exposure + readout + both delays exceed the trigger period, the frame rate drops to at
  least half. To keep the rate, shorten the exposure.

**Key point: the SROT board cannot drive or read these pins directly.** The ESP32 and the
RP2350 are 3.3 V parts. A 3.3 V trigger would overdrive a 1.8 V input, and a 1.8 V strobe
is below the ESP32's high threshold (0.75 x 3.3 V = 2.5 V), so it would never read as high.
The harness needs a level shifter both ways (a 1.8 V / 3.3 V dual-supply translator), and the
1.8 V supply for its low side. That goes to the hardware team with the trigger ask
([`upstream/pr-w-the-board-triggers-the-eyes.md`](../upstream/pr-w-the-board-triggers-the-eyes.md)).

## 2. The wiring

Kutum's USB is two controllers. Each has one blue (USB 3) port and one black (USB 2) port,
and **every one of our devices is USB 2**, so each controller is one shared 480 Mb/s bus for
whatever is plugged into either of its ports (`lsusb -t`: buses 2 and 4). A hub does not
add bandwidth: everything behind it shares the bus of the port it hangs from.

| controller | port | device | why |
|---|---|---|---|
| A | direct | DECXIN forward-left | the stereo pair goes on two buses, so one camera's bandwidth reservation can never refuse the other |
| A | direct | SROT board (CH340, 12 Mb/s) | the only command path; nothing between it and the Pi. A dropped board link is a surfacing vehicle |
| B | direct | DECXIN forward-right | the other bus |
| B | powered hub | GXVISION mono downward + Blue Robotics colour downward | the two cameras that sit together in the hull, on one short run. A drop here costs flow for about five seconds (below); a drop of the board link costs the run |

The hub: powered from the vehicle's 5 V regulator, not from a wall adapter; it must not feed
power back into the Pi's port; short shielded leads with strain relief and a ferrite near each
end. On Kutum today controller A is `xhci-hcd.1` (the left DECXIN and the board) and controller B
is `xhci-hcd.0` (the right DECXIN). udev names them `/dev/arati_cam_forward` (left) and
`/dev/arati_cam_forward_right`; how left was measured is in the rules file.
Camera identity is the physical path (`kutum/system/udev/99-arati-cameras.rules`), and
through a hub that path includes the hub port, so each camera keeps its name as long as it
stays in the same hub port and the hub in the same Pi port. Label both.

**When a hub drops a camera and brings it back,** the camera node reopens it in place, by
the same path, about five seconds after its last frame (`cameras/reopen.py`). Three reopens
in a row that do not recover leave it down and say so; since 2026-12-01 a camera that then
delivers for 30 s has recovered and its count starts again, so a hub that drops a camera
now and then never blinds it for the rest of a run (`measured-bars.md` section 69).

## 3. The load, estimated

**USB bandwidth.** A high-speed isochronous endpoint can reserve up to 3 x 1024 bytes per
125 us microframe, 24.6 MB/s, and the host gives periodic transfers at most 80 % of a bus,
about 48 MB/s. So **two cameras that each ask for the largest setting cannot share one bus**:
the second stream fails to start ("No space left on device"). What `uvcvideo` asks for depends
on what each camera reports for the mode, which is why the pair is split and why section 5
measures it per mode before anything is trusted.

**Power.** The DECXINs take at most 280 mA each from the Pi; Kutum has the 1.6 A USB budget
enabled (`usb_max_current_enable=1` on a 5 A supply). The mono and colour cameras draw from
the hub's supply. Their currents are unmeasured.

**CPU.** Decoding is the cost, not capture. Measured on Kutum (`measured-bars.md`, the MJPEG
decode bar): 6.84 ms for a 1280x720 frame, 1.77 ms for 640x360. Scaling by pixels, a
1920x1200 frame is about 17 ms. Two front cameras at 30 fps at full resolution are about one
core of four for decoding alone; at 60 fps, two. The colour camera adds nothing while its
stream is closed, which is why it is opened only for a colour task. The Hailo-8 is shared by
every detector (99 inferences a second standalone, `measured-bars` section 3), so the
detection rates of all cameras together are bounded by that, not by the cameras' 90 or 120
fps.

## 4. What this does not settle

- The front cameras' mode for stereo (resolution against decode cost and baseline accuracy):
  issue #515 and session 4 of the audit plan.
- Hardware trigger: needs the level shifter above, and the firmware's trigger output.
- The mono camera's modes and rates are in section 6; its current and its manual are not.
  The colour camera: unmeasured.

## 5. The bench rows (fill in on Kutum, then this page loses its "estimated")

| check | how | pass |
|---|---|---|
| each camera's modes | `v4l2-ctl -d DEV --list-formats-ext` per camera | **DECXIN pair, 2026-12-03: done.** Both list the same modes. The table above is short of two MJPG modes the cameras offer (1280x1024 and 1024x1024, at 90) and YUYV 1280x720 is 10 fps, as the bridge manual says. Which part of the sensor each mode sees is in `measured-bars.md` section 116 |
| bandwidth per mode | start the streams one at a time in the wiring above, each at its intended mode | all four stream together; no "No space left on device". **DECXIN pair, one per bus, 2026-12-03:** 90.08 / 90.09 fps together at 1920x1200, 119.99 / 119.99 at 1280x720; the other two cameras not yet plugged in |
| a 30-minute soak | all four streaming, the board linked, `dmesg -w` open | no USB disconnect, every rate held, nothing throttled |
| a hub drop | pull the hub's lead for 2 s, mid-soak, three times | both downward cameras back within 10 s each time, the board link never drops |
| current | a USB meter on each camera at its intended mode | under the port or hub budget with margin |
| underwater field of view | a target at a known distance in the tank | replaces the computed 51.7 / 35.5 deg |

## 6. Three cameras on Kutum, 2026-12-09

Bench, in air, the hull on a table. Raw `v4l2-ctl --stream-mmap` unless a row says otherwise.

| what | result |
|---|---|
| roles | `/dev/arati_cam_forward` (USB controller 1), `/dev/arati_cam_forward_right` and `/dev/arati_cam_downward` (both on controller 0) |
| DECXIN, free running (mode 0), 1280x720 MJPG | **120.23 fps** each |
| DECXIN as found | both stored in **hardware trigger (mode 2)**, manual exposure, and delivering **no frames** in 6 s: nothing was pulsing the trigger pin. Durbin's host leaves them in that mode on purpose; our profiles set mode 0 at every open, which is why the stack still sees them |
| DECXIN software trigger (mode 1) at `hue` 20, 30, 60, 90, 120 | **no frames**, set before the stream or during it. The manual says frames at the `hue` rate |
| DECXIN command trigger (mode 3), six writes of 100 to `hue` | **no frames**. The manual says one frame per write |
| mono camera identity | Sonix bridge `0c45:636d`, "USB 2.0 Camera", serial `SN0001`, USB 2.0, declares 500 mA |
| mono camera modes | MJPG 1280x720 at 120, 640x400 and 640x360 at 210; YUYV 1280x720 at 10, 640x400 and 640x360 at 35 |
| mono camera delivered | **211.25 fps** at 640x360, **210.52** at 640x400, **120.48** at 1280x720 |
| all three together | the stack's forward (60 requested, published at 40) and downward (**210 to 211 Hz**) with the right camera streaming beside them: **119.99 fps** at 1280x720, **90.09** at 1920x1200. No throttle flag; the Pi read 71 C |
| the capture launch (`capture_three.launch.py`, 1280x720 at 120 and 640x360 at 210) | all three roles publish. Through ROS the forward pair published at **79 and 82 Hz**, the downward at **210.6 Hz** |
| left and right stamps, free running | unrelated: nearest-stamp offset had a standard deviation of 77 ms over 12 s. A free-running pair is two cameras, not a stereo pair |
| downward picture | mean grey **0.16 of 255**: covered or face down. Flow refused every interval, so the flow chain into the board was not exercised |

**Key point: only the hardware trigger synchronises these cameras.** Modes 1 and 3 do nothing
on this bridge firmware (`01.00.00`), whatever the manual says.

**The mono camera's manual is missing.** Its modes are those of an OV9281-class global
shutter module behind a Sonix bridge. The vendor sheet we were handed for it
(`GXIVISION-LS1M02`) describes a different product: a two-lens module, 2560x720 at 30 fps,
"electronic rolling shutter". Nothing in it applies. Whether this module has a trigger
or strobe pad is unknown until the right sheet or the board itself is read.

## 7. Durbin: the stereo head's own controller

**State: RUNS TODAY on the bench for synchronised capture and inertial samples; frame
identity, calibration, depth and odometry are not done.** Durbin is a separate project and repository
(`fh1m/durbin`, private), written by the owner; the circuit is the hardware team's. It is a
XIAO ESP32-S3 with a BNO08x beside the two DECXIN modules. It pulses both trigger pins from
one output, captures both strobes, and timestamps the inertial samples on the same clock.
An earlier attempt is kept whole as `fh1m/durbin-prototype`, for reference only. Decided
2026-12-09:

- **Durbin is independent of the board.** It is a self-contained stereo-inertial head, like
  a ZED or a VersaVIS: no sync wire to the flight controller. Its clock is mapped onto
  Kutum's by the host. The trigger ask in
  [`pr-w-the-board-triggers-the-eyes.md`](../upstream/pr-w-the-board-triggers-the-eyes.md)
  is therefore not needed for the forward pair.
- **The goal is stereo visual-inertial odometry, fed to the existing localization filter**
  as measurements with covariance, not a second pose estimate beside it.
- **The board moves to Kutum's Ethernet port**, which frees a USB port. Until then the
  downward camera is unplugged to make room.

### Measured on Kutum, 2026-12-09 (`tools/trigger_check.py` in the Durbin repository)

1280x720 MJPG, exposure asked 600 us, both cameras in hardware trigger mode, 5 s each:

| trigger period | triggers | exposures, each camera | USB frames, each | exposure | trigger to exposure | right minus left |
|---|---|---|---|---|---|---|
| 33 333 us (30 Hz) | 152 | 152 | 152 | 604 us | 1 276 us | 0 us |
| 8 328 us (120.08 Hz) | 598 | 598 | 598 | 603 to 604 us | 1 276 to 1 347 us | -1 to 0 us |

No controller message was lost. The strobe is also live when a camera free-runs: the forward
camera at 60 fps under auto exposure showed 16 656 us periods and 8 298 us exposures.

**The cameras are slaved to the pulse only when the period is at least the exposure plus
9 440 us: 99.5 Hz at 600 us of exposure, 87 Hz at 2 ms, 74 Hz at 4 ms.** Measured by sweeping the
gap between two pulses in 20 us steps (Durbin `tools/trigger_window.py`):

| the next pulse arrives | what the camera does |
|---|---|
| up to 9 580 us after the last accepted one | kept running: the exposure starts on the camera's own 8 328 us frame timer, whenever the pulse came |
| from 9 600 us until the exposure plus 9 420 us | dropped: no exposure |
| the exposure plus 9 440 us or more after | slaved: the exposure starts 1 276 us after the pulse, every time. Edges measured at 600, 2 000, 4 000, 5 900 and 8 000 us of exposure |

So at 90 Hz and 60 Hz every pulse fired at exactly 1 276 us for a minute (5 401 and 3 581
pulses, left and right 0 us apart). At 120 Hz the pair runs on its own timer, kept in step:
86 450 of 86 450 exposures in 12 minutes, but the delay climbs 13.7 us a second and snaps
back every 110 s, cutting one exposure to 427 us; once in seven snaps the two cameras
snapped a frame apart, 1 499 us out of step for one pair. Every exposure is still stamped by
its strobe, and the pairs to drop are found from the strobes alone.

**90 Hz holds only up to 1.67 ms of exposure.** At 2 ms, a 90 Hz train gave 1 350 exposures
for 2 698 pulses; at 11 500 us it gave 2 609 of 2 609. In the slaved regime every pulse also
gives a picture of the exposure asked (434 of 434 at 2 ms, 369 of 369 at 4 ms, 326 of 326 at
5.9 ms). The exposure a pool needs has not been measured, so the rate is not fixed yet.

**120 Hz can be held in step, for exposures up to 1.8 ms.** The camera's frame is about
8 328.10 us. Durbin firmware 1.6 trims the trigger period in sixty-fourths of a microsecond
and holds the delay between 1 150 and 1 400 us: 86 456 of 86 456 exposures on each camera in
12 minutes, no re-timing, left and right within 1 us. Above about 1.8 ms of exposure the
cameras deliver only 60 pictures a second at 120 Hz (301 of 599 at 2.2 ms) while the strobe
still fires on every pulse: **a strobe is not proof of a picture.**

**Each picture is its own exposure's.** With the exposure stepped between 407 and 2 385 us
at 30 Hz, every picture's brightness was that of the exposure nearest it in time: 0
disagreements on both cameras in 6 of 6 runs, against 7 per run for the exposure before
(Durbin `tools/frame_identity.py`). Proved at 30 Hz, not yet at 120 Hz.

**Caution: the cameras must be in their 120 fps mode when triggered.** Left at 30 fps, which
is what OpenCV does unless told, the exposure is not what was asked (400 gave 603 us) and
the strobe pin goes silent at long exposures while the pictures still brighten.

**The inertial unit runs, on I2C.** It was silent under the prototype firmware, which never
pulsed its reset line. With that added (Durbin firmware 1.2.0) it started on 10 of 10
controller restarts: accelerometer 263 Hz, gyro 205 to 206 Hz, no message lost, and the
120 Hz trigger still gave 599 of 599 exposures with it streaming. Ten minutes beside a
90 Hz trigger: 153 684 and 120 090 samples (256.1 and 200.2 Hz), no sequence break. SPI cannot be selected on
this board: the unit answered on I2C under every setting of the mode pin and never on SPI
(0 of 97 resets), so it is strapped for I2C in hardware.

**Durbin's clock is known on Kutum to about half a millisecond.** 400 clock probes over USB:
residual 1.1 ms standard deviation over all of them (worst 6.6 ms), 0.5 ms keeping the
fastest quarter. That is the accuracy of any Durbin timestamp against board data, since
there is no wire between them.

**Caution: the controller's USB link to Kutum drops and comes back.** Seen with the port
held open and idle: the kernel logged a bad cable, error -71 and a port power cycle, and the
controller did not restart. A running trigger stream stops when its lease is not renewed, so
the cameras go dark until the host reconnects. Cable, connector or port: not determined.

### The circuit (revision 2.1)

| net | parts | what it does |
|---|---|---|
| trigger | GPIO4, 4.8 k in series, 10 k to ground at each camera | 3.3 V becomes **1.68 V** at pin 3 of both cameras, from one edge |
| loopback | GPIO4 through 100 ohm to GPIO7 | the controller timestamps its own trigger |
| strobe, each camera | pin 4 through 4.8 k to a 2N2222 base (10 k to ground), collector pulled to 3.3 V by 10 k, to GPIO1 and GPIO2 | inverts: **exposure start is the falling edge** at the GPIO. The transistor saturates, so that edge is fast and the rising one (exposure end) is late by its storage time |
| IMU | BNO08x on I2C at 400 kHz (GPIO5, GPIO6), interrupt on GPIO44; SPI pins wired, unused | |

GPIO43 is the boot ROM's serial output and sits on the IMU's address pin; GPIO1 to GPIO20
can glitch at reset, the trigger among them. Count frames only after a deliberate quiet gap.

### What its firmware does (read 2026-12-09, `durbin_firmware.ino`)

- Trigger from the RMT peripheral at 1 us resolution; high time 3 to 5 ms, as the manual requires.
- Edges from MCPWM capture at 80 MHz (group 0: loopback, left, right).
- Continuous streaming at any period from 8 200 to 35 000 us (firmware 1.3.0; the prototype
  allowed only 8 328 or 33 333), under a 750 ms keep-alive lease.
- Accelerometer and uncalibrated gyro at a 5 ms interval, stamped from the interrupt edge.
  When several interrupts arrive during one read only the newest is kept, and the count of
  the rest is reported. The report's own delay field is decoded and not applied to the
  fused-rate records.
- Lines are CRC-16 protected and carry a boot id and a message number.

### Durbin's own measurements, and how far to trust them

These come from the prototype's ledger, on the dev box with the same pair, written without
an independent optical check, which it says itself. The rows marked reproduced were measured
again on Kutum on 2026-12-09.

| claim | standing |
|---|---|
| both cameras report serial `01.00.00`; only the port tells them apart | **confirmed here** |
| exact exposure through `sharpness`, written on a running stream: 600 us asked, 603 to 604 measured | **reproduced here**. That a write before the stream is ignored: one source |
| trigger to strobe **1.276 ms** (the manual says 1.456) | **reproduced here**: 1 276 us at 30 Hz, up to 1 347 us at 120 Hz |
| a period of **8 328 us** holds every exposure (120.08 Hz) | **reproduced here**, 86 450 of 86 450 in 12 minutes, with the re-timing above |
| 8 340 us gave 104 strobes of 120; 10 050 us gave half; 11 111 us gave all | **explained here** by the dead window: 8 340 gave 107, 10 000 gave half, 10 050 and 11 111 gave all |
| the bridge holds the newest image until the next trigger, and a JPEG belongs to the strobe after the one its USB stamp suggests | **contradicted here** at 30 Hz: a picture at a new exposure reached Kutum 19 to 24 ms after the exposure write began, inside one 33.3 ms period |
| left and right strobes agree to 0 to 0.5 us | **reproduced here** (within 1 us). Electrical only, and expected: both come from one edge |
| USB "left" is strobe input R on that unit | **not so on Kutum**: strobe input L is the forward port. The mapping follows the ports, so it is identified at start-up |
| 800x600 corrupts USB buffers | one source |
| live streaming runs at 30 Hz; 120 Hz only in verified bursts; timing rejections of about 4.2 ms happen and are recovered | one source |
| the IMU sometimes stops at start-up, cause unknown | **explained here**: the prototype firmware never pulsed the reset line; with it, 10 of 10 starts |

**What Durbin does not have:** a stereo calibration (the prototype's vertical residual was 2
to 8 px), camera-to-IMU extrinsics, frame identity at 120 Hz, or odometry.

**Caution:** the prototype's host needs Python 3.14, NumPy 2, OpenCV 5 and CUDA, and Kutum
must keep NumPy 1.x. The new repository's core uses only the standard library and
`pyserial` for that reason.

### What waits for it on Arati's side

`stereo:=FILE` on `bringup.launch.py` starts `stereo_node`: for each box of the forward detector a range from both eyes, which the manager puts
beside the range the box's size gives. BUILT, flown in the simulator only (measured-bars 179). FILE is the pair's calibration in air, as
OpenCV's `stereoCalibrate` gives it: `{image_width, image_height, left: {K, D}, right: {K, D}, R, T_m, off_px}`, `off_px` being what it may be
wrong by along a row. The right eye's JPEGs are read from `stereo_right:=`, and a pair is two pictures stamped within 2 ms, so the stamps must be the exposure's.

### What comes next, in order

1. Inertial axes against the cameras, and its samples checked against the trigger clock.
2. Frame identity repeated at 120 Hz.
3. Metric stereo calibration and camera-to-IMU calibration, in air and again in water.
4. Stereo measurements with covariance into the localization filter.
