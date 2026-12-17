# fpv-osd — AI detection + OSD on a Raspberry Pi Zero 2 W

> 🇺🇦 Бортовий комп'ютер для FPV-дрона на Raspberry Pi Zero 2 W: ІІ-детекція людей і техніки,
> повний OSD з телеметрією польотника (Betaflight MSP / ArduPilot MAVLink), захоплення цілі
> тумблером з пульта, безпечне автостеження за ціллю, вихід на аналоговий відеопередавач. Спробувати без заліза: `python fpv_osd.py --demo --fb window`.

![demo](docs/demo.gif)

| Select | Lock | Follow | OSD |
|---|---|---|---|
| ![select](docs/osd-select.png) | ![lock](docs/osd-lock.png) | ![follow](docs/osd-follow.png) | ![osd](docs/osd-off.png) |

Turns a Raspberry Pi Zero 2 W into an onboard video computer for an FPV drone:

- **Analog video in** from any USB capture card (UVC grabber).
- **AI object detection** (YOLO26n, ONNX Runtime, ~5 fps on the Zero 2 W): people, cars, trucks, bikes.
- **Full OSD** drawn over the picture: artificial horizon, heading tape, speed, altitude, climb,
  battery (cell count auto-detected), RSSI, GPS sats, home distance and arrow, flight mode, armed timer,
  messages from the flight controller.
- **Target lock from the radio:** a 3-position switch selects the target and locks it; the box follows it
  between detections, and the offset from screen centre is shown (ready for a follow/steer mode).
- **Composite PAL/NTSC out** from the Zero's TV pads to a VTX or a monitor.
- **Telemetry over UART** from the flight controller, auto-detected:
  **MAVLink** (ArduPilot, PX4, INAV) or **MSP** (Betaflight), common baud rates tried automatically.
- **Power-pull safe:** designed to run with the read-only overlay file system, so you can just cut power.

```
camera ─► USB grabber ─► Zero 2 W ─► composite ─► VTX ─► goggles
                           ▲
           FC UART (MSP / MAVLink: attitude, GPS, battery, RC channels)
```

## Cameras

Any of these works; `--video auto` (default) takes a USB device first, otherwise the camera in the Zero's
own camera connector.

| Camera | How it connects | `--video` | Notes |
|---|---|---|---|
| **Pi camera in the Zero's CSI connector** — OV5647 (v1), IMX219 (v2), IMX708 (v3), IMX477 (HQ), IMX290/IMX462 (night) | 22-pin Zero ribbon cable | `auto` or `csi` | no grabber, no USB, lowest latency to the AI; needs `python3-picamera2` (installed by `setup_pi.sh`) |
| **Analog FPV camera** (Caddx, Foxeer, RunCam …) | USB grabber (EasyCap / UTV007 / MS2106) | `auto` or `/dev/videoN` | PAL forced by default (`--std`) |
| **USB webcam** (UVC) | USB | `auto` or `/dev/videoN` | MJPEG 640×480@30 |
| **IP / digital camera** (OpenIPC, RTSP cams, another Pi) | Wi-Fi / Ethernet | `rtsp://…`, `http://…`, `udp://…` | low-latency FFmpeg options set automatically |
| **HDMI source** (action cam, DJI/Walksnail goggles out) | HDMI→CSI board (TC358743) or USB HDMI capture | `csi` / `/dev/videoN` | |
| **Video file** | — | `path/to/video.mp4` | loops; for testing the AI and OSD |

The OSD and target lock are the same for every source. Only one camera is used at a time.

## Hardware

| Part | Notes |
|---|---|
| Raspberry Pi Zero 2 W | Raspberry Pi OS (Bookworm/Trixie), 64-bit |
| Camera | see [Cameras](#cameras); a CSI camera needs no extra parts |
| USB video grabber (UVC), if the camera is analog | must enumerate as `/dev/videoN`. **One device per USB port** — for grabber + Ethernet use a USB hub |
| Flight controller | any free UART |
| VTX / monitor | composite input |

### Wiring

| Zero 2 W | Connect to |
|---|---|
| GPIO14 (TX, pin 8) | FC UART **RX** |
| GPIO15 (RX, pin 10) | FC UART **TX** |
| GND (pin 6) | FC GND |
| TV pad (test point near the HDMI) + GND | VTX video in |
| 5 V (pin 2/4) | 5 V BEC, at least 2 A |

**Betaflight:** in Ports, enable *MSP* on that UART at 115200.
**ArduPilot:** `SERIALx_PROTOCOL = 2` (MAVLink2), `SERIALx_BAUD = 115` (115200).

## Install

```bash
git clone https://github.com/dimaseres-web/fpv-osd ~/fpv-osd
cd ~/fpv-osd
# put the model next to the script (see "Model" below), then:
bash setup_pi.sh      # UART, composite out, packages, service
sudo reboot
```

`setup_pi.sh` disables the serial console and Bluetooth (so the full UART is on GPIO14/15), switches the
video output to composite PAL, installs OpenCV / NumPy / pySerial and ONNX Runtime and enables the
`fpv-osd` systemd service.
If `pip install onnxruntime` hangs on the Zero (low RAM), download the aarch64 wheel on a PC, put it into
`~/fpv-osd/wheels/` and run `bash setup_pi2.sh` instead — it unpacks the wheel directly.

Optional: `bash wifi_robust.sh` (Wi-Fi power save off + reconnect watchdog), and turn on the read-only
overlay with `sudo raspi-config nonint do_overlayfs 0` so power can be cut at any time.

## Model

The detector expects an end-to-end YOLO26 ONNX model with a 320×320 input:

```bash
pip install ultralytics
yolo export model=yolo26n.pt format=onnx imgsz=320 int8=True
mv yolo26n.onnx yolo26n-320-int8.onnx
```

and a `yolo26n-320.names.txt` file with one class name per line (COCO order).

## Web settings page

Open **http://&lt;zero-address&gt;:8080** from a phone or laptop on the same Wi-Fi. It is a dark
"cockpit" page that works on a phone: status pills (link, armed, mode, target, follow), speed / heading /
altitude / climb / battery / RSSI / satellites / AI fps tiles, an artificial horizon, and tabs for status,
settings and recordings.

- live OSD picture (~8 fps) — see what the drone sees without goggles;
- status: video source, AI fps, telemetry, battery, RSSI, GPS, target and follow state, switch positions;
- **tap a detected object in the picture to lock it** (works without any radio switch), *Release* to drop it;
- with `--follow-ch 0` a **FOLLOW** button replaces the radio switch: the page must re-confirm it every
  second, so closing the page, switching tabs or losing Wi-Fi stops following within 2.5 s. ArduPilot still
  has to be in GUIDED, and all the other hold rules apply;
- every setting (camera, PAL/NTSC, AI classes and threshold, UART, lock/follow channels…) with a
  *Save & restart* button. Settings go to `config.json`; command-line options still override it;
- **REC** — DVR: records the OSD picture (what you see in the goggles, with boxes and telemetry) to
  `rec/YYYYmmdd-HHMMSS.avi` (MJPEG, plays anywhere). The **DVR** tab lists recordings for download.
  It refuses to start with less than 300 MB free and stops by itself below 150 MB.

Turn it off with `--web 0`.

## Video to Mission Planner / QGroundControl

`--stream udp://<laptop-ip>:5600` sends the OSD picture (camera + OSD + AI boxes + lock) as H.264 RTP
using the Pi's hardware encoder. Mission Planner shows it in the HUD with its default video source
(right-click the HUD → *Video* → *Set GStreamer Source*, UDP 5600):

```
udpsrc port=5600 caps=application/x-rtp ! rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGRA ! appsink name=outsink
```

QGroundControl: *Application Settings → Video → UDP h.264 Video Stream*, port 5600.

The encoder needs RAM: it refuses to start with less than 150 MB free and stops below 60 MB. On a Zero
that already streams its camera (go2rtc / MediaMTX) leave `--stream` off and point Mission Planner at the
existing camera stream instead:

```
rtspsrc location=rtsp://<pi>:8554/cam latency=0 ! rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGRA ! appsink name=outsink
```

## Try it on a PC (no hardware)

```bash
pip install -r requirements.txt
python fpv_osd.py --demo --fb window      # fake video, telemetry and targets; lock switch cycles by itself
python fpv_osd.py --demo --shot osd.png   # save one frame
```

## Usage

```bash
python3 fpv_osd.py                    # all defaults (auto video, auto protocol, /dev/fb0)
python3 fpv_osd.py --fb window        # desktop window instead of the TV out (for testing on a PC)
python3 fpv_osd.py --std ntsc --size 720x480   # NTSC camera and TV out
python3 fpv_osd.py --no-ai            # OSD only
```

| Option | Default | Meaning |
|---|---|---|
| `--video` | `auto` | `csi`, `/dev/videoN`, `rtsp://…`, a file; auto = USB device, else CSI camera |
| `--std` | `pal` | grabber input standard: `pal` (720×576, 25 fps), `ntsc` or `auto` |
| `--uart` / `--baud` | `/dev/serial0` / `0` | serial port (0 = try common baud rates), `socket://host:port`, or `udp://127.0.0.1:14560` to share a MAVLink bridge/router — then fpv-osd sends no heartbeat (it would hide a lost GCS from ArduPilot's failsafe) and asks only for the messages it needs |
| `--proto` | `auto` | `mavlink`, `msp` or auto-detect |
| `--classes` | `person,car,truck,bus,motorcycle,bicycle` | which classes to show, empty = all |
| `--conf` | `0.4` | detection threshold |
| `--cells` | `0` | battery cells (0 = auto from voltage) |
| `--lock-ch` | `7` | RC channel of the 3-pos target lock switch (0 = none, lock by tapping the web page) |
| `--follow` | `off` | auto-follow: `yaw` (turn only) or `full` (turn + keep distance) |
| `--follow-ch` | `9` | RC channel of the FOLLOW switch (0 = FOLLOW button on the web page) |
| `--sel-ch` | `8` | RC channel of a pot that picks the target left/right (0 = nearest to centre) |
| `--no-horizon` | | hide the artificial horizon |
| `--stream` | | `udp://host:5600`: OSD picture as H.264 RTP for Mission Planner / QGC |
| `--web` | `8080` | settings web page port, 0 = off |
| `--fb` | `/dev/fb0` | `window`, or `none` = picture only on the web page (no TV out) |

### Target lock

Assign a 3-position switch on the radio to the `--lock-ch` channel:

| Switch | OSD |
|---|---|
| low | off |
| middle | **SELECT** — yellow frame on the candidate (nearest to centre, or moved with the `--sel-ch` pot) |
| high | **LOCK** — red frame follows the target, line from the centre, `dx/dy` offset shown; **LOST** if not seen for 1.5 s |

Between AI results (the detector runs at ~4 fps on a Zero, the video at 15) the locked box is moved on
every video frame by template matching: the target's patch is cut from the exact frame the AI boxed and
searched for around where it should be now. That also catches up the AI's own delay. In a synthetic test
(target crossing the picture at 1.3 screen widths/s, AI every 4th frame, 3 frames late) the box error fell
from 17 px to 0.5 px, so the auto-follow steers on where the target is, not where it was a quarter second
ago. Only the box position comes from the matcher; "target seen" is still decided by the AI alone.

The tracker also keeps a motion model of the target (its speed across the picture). When the target is briefly
hidden — behind a tree, a car, a missed detection — it searches where the target should be *now*, not where
it was last seen, and the OSD draws a dashed **PREDICT** box there. So a walking person who disappears for
half a second is picked up again on the other side. The prediction is only used for search and display:
auto-follow never steers on a predicted position (it holds with TARGET HIDDEN).

RC channels are read from the FC (MSP_RC on Betaflight, RC_CHANNELS on MAVLink), so nothing extra
needs wiring.

### Auto-follow (`--follow yaw|full`)

The drone turns to keep the locked target in the centre (`yaw`), and optionally moves forward/back to
keep the distance it had at the moment of locking (`full`, judged by the box size).
It is **off by default** and is built so the pilot can always take over:

| Safety layer | What it does |
|---|---|
| FOLLOW switch on the radio (`--follow-ch`) | the **same switch** turns on *MSP OVERRIDE* (Betaflight) or *GUIDED* (ArduPilot) in the FC. Switch down = the FC ignores the Pi completely, even if the Pi hangs |
| Pilot keeps throttle and roll | Betaflight: only pitch and yaw are taken over (`msp_override_channels_mask = 10`) |
| Hard limits | Betaflight: yaw ±120 µs, pitch +150/−100 µs around centre (`--follow-pitch`), slew-rate limited. ArduPilot: `--follow-speed` (2 m/s) and `--follow-yaw` (30°/s) |
| Hold when in doubt | target LOST, no lock, AI stalled > 0.6 s, no video, telemetry older than 1 s, disarmed, RSSI < 30 %, ArduPilot not in GUIDED / not a copter → centred sticks / zero velocity, reason shown on the OSD (`FOLLOW HOLD: …`) |
| No chasing | never moves closer if the target fills more than half of the frame or is off to the side |
| Link loss | ArduPilot stops by itself if velocity commands stop for 3 s; Betaflight returns the sticks to the pilot 300 ms after MSP commands stop |

**Betaflight setup.** MSP override is part of the standard firmware (4.3+). Channel map must be the
default `AETR1234` (ELRS/CRSF default). In the CLI — 10 = raw channels 2 (pitch) and 4 (yaw):

```
set msp_override_channels_mask = 10
save
```

In *Modes*, put **MSP OVERRIDE** on the FOLLOW switch, and fly in **ANGLE** mode.
Run with `--follow yaw --follow-ch <switch channel>`.

**ArduPilot setup (copter).** Put **GUIDED** on a flight-mode switch position and point `--follow-ch` at
the channel of that switch (`FLTMODE_CH`), so selecting GUIDED is what turns following on.
GUIDED needs a position estimate (GPS, or optical flow / external navigation).

**Before the first flight:** props off, armed on the bench, lock a person, flip FOLLOW and check that the
motors respond in the right direction (target on the right → yaw right). Then stop the service
(`sudo systemctl stop fpv-osd`) with FOLLOW on and check what the FC does with no commands. First real
test: `--follow yaw` only, high and away from people.

### Simulation (ArduPilot SITL)

`sim/sitl_follow.py` flies the whole loop against ArduCopter SITL: SITL flies the drone, the script plays
the camera + AI (a walking person projected into a virtual camera from the drone's real pose, 5 Hz,
0.2 s latency, a parked car as a distractor) and the **same** Targeter/Follower code sends commands
through fpv_osd's own MAVLink link.

```bash
arducopter -S --model + --defaults copter.parm -I0     # in the ArduPilot tree / WSL
python sim/sitl_follow.py                              # ~2 min, prints a report + docs/sitl_follow.png
```

![SITL follow](docs/sitl_follow.png)

Result of the last run (`--follow full`, person walking 1.5 m/s, straight → turn → circle):

| Check | Result |
|---|---|
| heading error to the person while following | median 6°, 95 % < 10° |
| distance kept (15 m at lock) | median 15.5 m, 12–20 m |
| person hidden for 3 s | HOLD after 0.6 s (`TARGET HIDDEN` → `TARGET LOST`), re-acquired when visible again |
| AI stalls for 2 s | HOLD (`AI STALLED`) |
| FOLLOW switch off | commands stop, ArduPilot stops the drone by itself (< 0.1 m/s) |

#### Betaflight SITL (MSP override)

`sim/bf_sitl_follow.py` runs the same scenario against **Betaflight SITL** (the real firmware, with the
Betaflight SITL test harness flying a quad model). fpv_osd talks MSP to the FC on UART2 exactly as on the
drone; MSP OVERRIDE is on the FOLLOW switch, `msp_override_channels_mask = 10`.

```bash
python3 sim/bf_sitl_follow.py --bf ~/betaflight        # Linux / WSL, Betaflight built with `make TARGET=SITL`
```

![Betaflight SITL follow](docs/bf_sitl_follow.png)

| Check | Result |
|---|---|
| throttle touched by the override | never (stayed at the pilot's 1500 µs the whole flight) |
| heading error / distance (15 m at lock) | median 9°, distance median 14.9 m (12–19 m) |
| person hidden / AI stall | HOLD, pitch and yaw sticks centred |
| **Pi goes silent** with FOLLOW on | the FC drops the override by itself (300 ms) — sticks back to the pilot |
| FOLLOW switch off | sticks back to the pilot immediately |

Betaflight's source showed a dangerous trap that the simulation now guards: `MSP_RC` reports channels as
roll, pitch, **yaw, throttle**, while `MSP_SET_RAW_RC` takes the receiver order roll, pitch, **throttle,
yaw**. Copying one into the other would have put the yaw command on the throttle.

The first version of the ArduPilot simulation found two real bugs that are now fixed: it kept steering on the
last box for 1.5 s after the person disappeared, and with a P-only distance loop it fell 14 m behind a
walking person (now PI).

## Troubleshooting

| Symptom | Cause |
|---|---|
| `NO TELEMETRY` | TX/RX swapped, MSP/MAVLink not enabled on that FC UART, or a login console still on the UART |
| `NO VIDEO` | grabber not detected — check `dmesg` for `error -71` (USB wiring / two devices on one port) |
| text over the picture | console on tty1 — `sudo systemctl mask getty@tty1` |

Debug tools: `uart_sniff.py` (raw UART check at several bauds), `tm_debug.py` (prints parsed telemetry).

## License

MIT — see [LICENSE](LICENSE). The YOLO model is not included; Ultralytics models are AGPL-3.0.
