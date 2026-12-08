# Four cameras on Kutum: the DECXIN manuals, the wiring and the load

**2026-12-01.** The vehicle carries four USB cameras: two DECXIN AR0234 global-shutter
modules as the forward stereo pair, the GXVISION S1MO3 monochrome downward camera for
navigation (flow, tiles), and a Blue Robotics Low-Light colour camera looking down beside
it, streamed only when a task needs downward colour. With the SROT board that is five USB
devices against Kutum's four ports. The owner decided on a powered hub. This page is the
wiring that follows from that, what the vendor manuals say, and what is still unmeasured.

**State: BUILT, NEVER FLOWN.** Since 2026-12-03 the two DECXIN modules are on Kutum, named
by udev and measured (`measured-bars.md` section 116); the rows of section 5 that they could
fill are filled. The downward mono camera, the colour camera and the hub are not plugged in
yet, so every number about them is still a vendor claim or arithmetic.

**The mono camera is the flow sensor and nothing else.** `dwn_detect:=false` (in
`~/mongla/deck/bringup.yaml` once the module is fitted) gives it to optical flow alone, decoded
to one channel, with no detector in its process; the reader accepts 8-bit `GREY` as well as
MJPG and YUYV, whichever the module grants (`measured-bars.md` section 118). Downward colour,
when a task needs it, is the Blue Robotics camera's job.

## 1. The manuals

The vendor sent two documents on request; they are not published anywhere. They are kept
out of this repository, because it is public and the documents are the vendor's, and live
beside the deck instead:

| file | what it is |
|---|---|
| `~/mongla/datasheets/decxin/DECXIN-2M-2159V2-module-spec.pdf` | the module's sample approval sheet (10 pages, Chinese): sensor, lens, modes, power, drawing, inspection limits |
| `~/mongla/datasheets/decxin/TPT_U20-AR0234-manual-V1.2.pdf` | the USB bridge board's operating manual (9 pages, Chinese): UVC controls, trigger modes, trigger timing, pinout |

Both are on the dev box and on Kutum, and `kutum/backup.sh` pulls `~/mongla/datasheets`.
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
is `xhci-hcd.0` (the right DECXIN). udev names them `/dev/mongla_cam_forward` (left) and
`/dev/mongla_cam_forward_right`; how left was measured is in the rules file.
Camera identity is the physical path (`kutum/system/udev/99-mongla-cameras.rules`), and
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
- The mono and colour cameras' own modes, rates and currents: unmeasured.

## 5. The bench rows (fill in on Kutum, then this page loses its "estimated")

| check | how | pass |
|---|---|---|
| each camera's modes | `v4l2-ctl -d DEV --list-formats-ext` per camera | **DECXIN pair, 2026-12-03: done.** Both list the same modes. The table above is short of two MJPG modes the cameras offer (1280x1024 and 1024x1024, at 90) and YUYV 1280x720 is 10 fps, as the bridge manual says. Which part of the sensor each mode sees is in `measured-bars.md` section 116 |
| bandwidth per mode | start the streams one at a time in the wiring above, each at its intended mode | all four stream together; no "No space left on device". **DECXIN pair, one per bus, 2026-12-03:** 90.08 / 90.09 fps together at 1920x1200, 119.99 / 119.99 at 1280x720; the other two cameras not yet plugged in |
| a 30-minute soak | all four streaming, the board linked, `dmesg -w` open | no USB disconnect, every rate held, nothing throttled |
| a hub drop | pull the hub's lead for 2 s, mid-soak, three times | both downward cameras back within 10 s each time, the board link never drops |
| current | a USB meter on each camera at its intended mode | under the port or hub budget with margin |
| underwater field of view | a target at a known distance in the tank | replaces the computed 51.7 / 35.5 deg |
