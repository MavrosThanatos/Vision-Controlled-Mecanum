# 4WD Mecanum Wheel Platform Controlled by Camera Detection

A four-wheel mecanum robot driven by holding coloured cards in front of a camera. No remote,
no joystick, no phone app — the camera sees a card, decides what it means and where it is in
frame, and the robot translates, strafes or rotates accordingly.

![The platform, front three-quarter view](docs/front_with_pi.jpg)

Perception runs on a Raspberry Pi 4. Real-time motor control and every safety reflex run on a
Raspberry Pi Pico W. The two are joined only by Wi-Fi, over a small ASCII protocol called RMP.

---

## What it does

Hold a card up; the robot obeys. Lower it and the robot stops — the card is a dead-man's
handle, not a toggle.

```
camera → segment → classify → temporal filter → command → RMP over Wi-Fi → mixer → motors
```

The layer boundary that keeps this debuggable: **the vision side never emits motor values.**
It emits a body-frame velocity triple `(vx, vy, ωz)`, normalised −1…+1, with **+vx forward,
+vy left, +ωz counter-clockwise**. Only the Pico turns that into four wheel speeds. Swapping
the camera for a keyboard is a one-file change, and that is exactly how the drive path was
tested before any camera existed.

### The card set

| Card | Command | Meaning |
|---|---|---|
| 🔴 Red | `STOP` | Immediate stop, bypasses every comfort filter. Latches SAFE. |
| 🟡 Yellow | `ARM` | Enable motion. Nothing moves until this is seen. |
| 🟢 Green | `TRANSLATE` | Drive in the direction the card is held. |
| 🔵 Blue | `ROTATE` | Spin, direction by which side the card is held. |
| 🟣 Violet | `DISARM` | Return to SAFE. |

Hue assignment is a safety decision, not an aesthetic one: an accidental red fails *toward*
stopping, and the two fail-dangerous commands sit on the hues rarest indoors.
`cards/commands.py` records the reasoning and names the revert.

**Steering is a nine-cell grid by default** — where the card sits in frame picks one of eight
directions, and the centre cell is stop, like a d-pad. `--steering proportional` restores
speed-follows-distance behaviour.

---

## Hardware

![Side view — Pi on the upper deck, Pico and drive electronics below](docs/side_with_pi.jpg)

| Part | Role |
|---|---|
| Raspberry Pi 4 (1 GB) | Perception and behaviour. Pi OS Lite 64-bit, headless. |
| Raspberry Pi Pico W | Motor control, safety FSM, sonar. Sits on the Freenove carrier PCB. |
| OV5647 camera (CSI) | Points **backwards at the operator**, on the servo bracket. |
| 4× mecanum wheels | Independent drive, roller pairs on opposite diagonals. |
| HC-SR04 + servo | Forward obstacle sensing, three-sector sweep. |
| 8× WS2812 | Status colours. |
| 2S Li-ion pack | Motors and Pico. The Pi runs from its own USB power bank. |

### How it is all connected

```
USB power bank ──► Raspberry Pi 4 ──CSI ribbon──► OV5647 camera (on servo bracket)
                          │
                          │  Wi-Fi only — no wires between the two boards
                          │  Pi is the access point:  picocar-net, 192.168.42.1
                          │  Pico is a station:       192.168.42.5, TCP :8899
                          ▼
2S pack ──► Freenove carrier PCB ──► Pico W ──► 4× motors, buzzer, WS2812, sonar, servo
```

**There is no wire between the Pi and the Pico.** The Pi hosts its own access point, so venue
Wi-Fi is never involved — no client isolation, no captive portal, and no credentials compiled
into the firmware to reflash on site.

### Pin map

![Drive deck with the Pi removed — Pico centre, motor headers left and right, sonar at the end](docs/top_without_pi.jpg)

Traces on the carrier PCB; there is no alternative wiring. Drive is phase/magnitude — one pin
of each pair carries the PWM duty, the other is held low. Brake is both high, coast is both low.

| Wheel / device | GPIO pair | **Drive for forward** | Other |
|---|---|---|---|
| Left front (LF) | 18 / 19 | **19** | 18 |
| Left rear (LR) | 21 / 20 | **20** | 21 |
| Right rear (RR) | 7 / 6 | **6** | 7 |
| Right front (RF) | 9 / 8 | **8** | 9 |
| Buzzer | 2 | | |
| Battery sense | 26 (ADC0) | | |
| Ultrasonic trig / echo | 4 / 5 | | |
| Servo (pans the sonar) | 13 | | |
| WS2812 ×8 | 16 | | |

PWM via the arduino-pico core's `analogWrite` at `analogWriteFreq(500)` /
`analogWriteRange(1000)`. The servo is driven with the `Servo` library, never `analogWrite` —
that gives no microsecond units and produces about a third of the real travel.

Two things worth knowing before adding hardware:

- **GPIO 2 (buzzer) shares PWM slice 1 with GPIO 18 (LF reverse).** The core's `tone()` runs on
  PIO so it is safe, but any PWM-based buzzer would silently retune a wheel's carrier. Slice is
  `(gpio / 2) % 8`.
- **The buzzer is passive** (~2 kHz resonant) and needs an AC drive, not a level.

`pins.h` is the single source of truth for wheel identity and polarity. A wrong-spinning wheel
is fixed by swapping that row's pin pair — never by a sign flip in the mixer.

### Mixer

```
LF = vx − vy − k·ωz
LR = vx + vy − k·ωz
RF = vx + vy + k·ωz
RR = vx − vy + k·ωz
```

Then normalised by `max(1, max|w|)` — **scaled, never clipped.** Clipping distorts the
commanded heading; scaling preserves it and only reduces magnitude.

### Measured constants

| Constant | Value | Note |
|---|---|---|
| `MIN_DUTY` | 280 (28 %) | Measured free-spinning on blocks, so a lower bound. |
| `k` (omega gain) | 400 (0.4) | Rotation-authority trim, not a coupling fix. |
| Battery divider | 4.2 | Calibrated off a pack fresh from the charger's CV stage. |
| Watchdog margin | 260 ms | 250 ms limit plus one 20 ms control tick, measured. |

`MIN_DUTY` is a system-level fact rather than a motor detail: every nonzero command is lifted
onto `[280, 1000]`, so the platform has **no gentle end to its speed range on any axis.**
"Creep forward slowly" is not a command it can execute open-loop.

---

## Running it

### Prerequisites

- Arduino IDE (ships `arduino-cli`), `rp2040` core 6.0.0, `Adafruit_NeoPixel`
- Pi OS Lite 64-bit on the Pi, `picamera2` and OpenCV installed **before** the hotspot goes up
- Your laptop joined to `picocar-net` for every step that talks to the robot

> `picocar-net` has no uplink. The Pi 4 has one radio and cannot reliably be an access point
> and a station at once, so `apt` stops working once the hotspot is up. **Do every package
> install before you switch over.**

### Credentials — `.env`

Every SSID and password in this project is read from one gitignored `.env` at the repo root.
Nothing is hardcoded, and nothing credential-bearing is committed.

```bash
cp .env.example .env      # then fill in WIFI_SSID_0 / WIFI_PSK_0
```

| Consumer | How it reads `.env` |
|---|---|
| Pico firmware | `firmware/gen_wifi_secrets.py` generates `wifi_secrets.h`, which `flash.bat` regenerates before every compile |
| Pi access point | `raspberry_pi/setup_ap.sh` builds the `nmcli` profile from the same values |

The Pico has no filesystem to read a `.env` from at runtime, so its credentials must be
compiled in — but they are generated, not written into a tracked source file. Both the `.env`
and the generated `wifi_secrets.h` are gitignored; building without a `.env` stops at a
`#error` telling you to make one.

**One file feeds both ends on purpose.** Typing the password twice is how you get a Pico
reporting `BADAUTH` while the AP looks perfectly healthy — a mismatch that presents as a radio
problem and gets debugged on the wrong board.

`WIFI_PSK_0` is a safety control rather than hygiene: RMP is last-connection-wins on accept, so
anyone who can reach port 8899 can evict the Pi and drive the robot. It must be 8+ characters
or the AP profile silently fails to activate. Entries 1 and 2 are DHCP fallbacks for a bad RF
environment, and must be **2.4 GHz** SSIDs — the Pico W has no 5 GHz radio and reports a
5 GHz-only network as `NONET`, not as a wrong password.

### 1. Flash the Pico

```bat
firmware\flash.bat
```

Compiles and uploads `firmware/pico_rmp_car`. **Close `monitor.bat` first** — it holds
the port, which blocks the 1200-baud bootloader reset and fails with `No drive to deploy`.

The port and the `arduino-cli` path are defaults, not facts about your machine — both
scripts take an override:

```bat
set PICO_PORT=COM7
set ARDUINO_CLI=D:\arduino-cli\arduino-cli.exe
firmware\flash.bat
```

### 2. Bring up the robot's network

The Pi hosts the access point; the Pico joins it at a static address.

| Thing | Value |
|---|---|
| SSID | `picocar-net` |
| Pi (gateway, AP) | `192.168.42.1` |
| Pico W | `192.168.42.5` (static) |
| Subnet | `192.168.42.0/24` |
| RMP port | `8899` |

The Pico sits low in the range deliberately — NetworkManager's shared mode leases from the
upper part of the `/24`, so `.5` stays permanently clear of the DHCP pool.

Copy `.env` and `raspberry_pi/setup_ap.sh` to the Pi over whatever network it is on
now — this is the one step that runs before `picocar-net` exists, so `deploy.ps1`
cannot do it for you. Then build the access point:

```bash
./setup_ap.sh             # create or update the profile
./setup_ap.sh --up        # ...and activate it now
./setup_ap.sh --persist   # ...and make it the boot default
```

`--up` is deliberately a separate step: a hotspot that comes up at boot before it has ever
been tested locks you out of a headless Pi. **Your SSH session dies when it activates**, which
is expected — join `picocar-net` from your laptop and reconnect to `192.168.42.1`.

Re-running is safe. An existing profile is modified in place rather than duplicated, so this
is also how you change the password later.

Verify all three agree before going further:

```bash
nmcli -t -f NAME,DEVICE,STATE connection show --active   # picocar-ap on wlan0
ip addr show wlan0 | grep 'inet '                        # 192.168.42.1/24
iw dev wlan0 info | grep type                            # type AP
```

The Pico joins on its own and holds `192.168.42.5`. After a Pi reboot expect up to a minute of
fallback banners while it re-probes — that is information, not a fault.

### 3. Deploy the Pi code

From the repo root, laptop on `picocar-net`:

```powershell
.\raspberry_pi\deploy.ps1              # code + tests
.\raspberry_pi\deploy.ps1 -NoTests     # code only
```

### 4. Calibrate the cards

Open `http://192.168.42.1:8080/` first — calibrating without the debug stream means aiming a
camera you cannot see through.

```bash
cd ~/picocar/raspberry_pi
python3 -m tools.calibrate_cards            # all five, in order
python3 -m tools.calibrate_cards --check    # verify what you have
```

This writes `cards.json`, which holds the measured hues **and the exposure, AWB and ISP
saturation they were measured through**. It belongs to a lighting setup, not to the cards:
relock 3A or change the room lighting and you must recalibrate.

### 5. Drive

```bash
cd ~/picocar/raspberry_pi
python3 -m tools.gesture_drive              # drive
python3 -m tools.gesture_drive --dry-run    # full pipeline, no socket opened
python3 -m tools.gesture_drive --no-stream  # headless
```

**Start with `--dry-run`, on blocks.** It runs everything and prints the velocity triple it
*would* have sent, with the robot unable to move. Watch the annotated view at
`http://192.168.42.1:8080/` while it runs.

Run it over `ssh -t` if you drive it from the laptop — without a TTY, Ctrl-C may drop the ssh
client and leave the process running on the Pi.

### Driving from a keyboard instead

```bash
cd ~/picocar/raspberry_pi
python3 tools/manual_console.py
```

Occupies the exact slot the camera pipeline does and sends identical frames. **Never run both
at once** — they fight over the camera and the port.

### Session start

A run that dies badly leaves the camera held, and the next one then fails inside `Picamera2()`
rather than anywhere informative. Kill stragglers and confirm the camera was released before
deploying — `SIGINT` first, because `gesture_drive` catches it and stops the robot under
command rather than leaving it to the watchdog:

```bash
pkill -INT -f "tools\." ; sleep 2 ; pkill -KILL -f "tools\."
```

### Tests

```bash
python tests/test_frame.py            # RMP codec, Python side
python tests/test_filter_mapping.py   # filter and mapping, injected time
python tests/test_yuv_split.py        # plane extraction at padded strides
python tests/test_api_contracts.py    # cross-module seams, by AST
python tests/test_link.py             # link against a fake Pico
```

The C++ codec runs its half of the shared vectors **on the Pico at boot**
(`RMP_SELFTEST=1`) — there is no host C++ compiler here, which makes that test stricter than a
host one, not weaker.

---

## Protocol (RMP v1)

```
$<seq>,<VERB>[,<arg>]*<CK>\n
```

`$` starts a frame and is the resync point · `<seq>` wraps 0–9999 · `<CK>` is two hex digits,
the XOR of everything strictly between `$` and `*` · 64 bytes max. Example:
`$0042,MV,500,-250,0*3C`

**Pi → Pico:** `MV` · `STOP` · `ARM` · `DISARM` · `PING` · `CFG` · `SCAN` · `BEEP`

**Pico → Pi:** `HELLO` · `ACK` · `NACK` · `STAT` (5 Hz) · `SECT` (10 Hz) · `EVT`

`MV` is re-asserted every 100 ms even when unchanged, and the watchdog is 250 ms. A protocol
where "no message" means "keep doing what you were doing" cannot be made safe by any amount of
application logic; here it means "you have 250 ms to live." No floats go on the wire —
velocities are integer milli-units, −1000…+1000.

---

## Safety

Four independent kill paths, at every moment:

- **Red card** — STOP on a 2-of-3 vote, bypassing every comfort filter.
- **Ctrl-C** — sends `STOP` then `DISARM`, then closes.
- **Pico power switch.**
- **Doing nothing** — lower the card and the command becomes zero. If the Pi dies outright the
  Pico brakes in a measured 260 ms, unaided.

That last one has been tested the only way it can be: the Pi's power was cut mid-drive, and the
Pico braked and latched SAFE on its own.

Beyond that, the Pico runs a **tier-1 forward clamp** — under `SONAR_STOP_CM` the forward
component dies while strafe and reverse pass through untouched. It only ever *removes* motion,
never originates it, which is why it is safe to run unconditionally with no Pi attached.

---

## Repository layout

```
.env.example        credential template — copy to .env, which is never committed
firmware/
  pico_rmp_car/     the firmware — motors, mixer, RMP session, safety FSM, sonar, LEDs
  gen_wifi_secrets.py   .env -> wifi_secrets.h, run by flash.bat every build
  flash.bat         compile + upload      monitor.bat  serial console
raspberry_pi/
  camera/           picamera2 capture, MJPEG debug stream
  cards/            detection, temporal filter, camera-to-body mapping, overlay
  tcp_client/       RMP codec and link
  tools/            gesture_drive, manual_console, calibrate_cards
  setup_ap.sh       build the Pi's access point from .env
  deploy.ps1        push the Pi-side source to the robot
tests/              shared RMP vectors and the laptop-runnable tests
docs/               platform photos
```

---

## Limitations, stated honestly

- **No rear or side sensors.** The sonar sees a ±60° forward cone; a chair leg directly abeam is
  invisible. Reversing is blind.
- **No gentle speeds.** `MIN_DUTY` puts a floor under every axis — the slowest possible spin is
  ~150°/s. Closed-loop speed control would need encoders the kit does not have.
- **~230 ms gesture-to-wheels latency**, dominated by the ~165 ms temporal filter. That filter is
  what stops detection flicker from chopping motion, and it is one tunable constant.
- **`cards.json` is tied to its lighting.** Change the room light and recalibrate.
- **Sector readings go stale the moment the servo leaves them.** Telemetry carries per-sector
  age; over 800 ms is treated as unknown, never as clear.
- **Obstacle avoidance is stopping, not steering.** Tier-2 escape manoeuvres are descoped.
