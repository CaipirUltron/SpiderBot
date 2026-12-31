# Spider Quadruped — Firmware & Bench Bring-Up Guide

PlatformIO firmware workspace for the 12-DoF Quadruped Spider Robot.
For a full, course-style deep dive into PlatformIO, `platformio.ini`, every class (`FaceRig`, `LegKinematics`, `GaitEngine`, `DisplayDriver`, `ServoDriver`, `I2cScanner`), the YAML code-gen pipeline, and Adafruit libraries, see **[`docs/README.md`](./docs/README.md)**.

Currently configured with two standalone **Arduino UNO** bring-up environments before moving to the ESP32:
* **`env:uno_servo_test`** *(default)* — PCA9685 12-servo calibration CLI, YAML mechanical limits, live `↑`/`↓` `1 µs` nudging, and 4-beat crawl demo gait.
* **`env:uno_oled_test`** — 0.96" I2C OLED (`SSD1306`) bring-up and 4-eye parametric anime face rig.

---

## 1. Project Layout

```text
config/
├── oled_face.yaml                   # Single source of truth for OLED eye geometry, startup mode & mood presets
└── servo_calibration.yaml           # Single source of truth for per-joint channels, limits & neutral_us

firmware/
├── platformio.ini                   # Build environments (uno_servo_test, uno_oled_test) & lib_deps
├── README.md                        # This guide
├── scripts/
│   ├── gen_oled_config.py           # PlatformIO pre-build hook: oled_face.yaml -> OledFaceConfig.hpp
│   └── gen_servo_calibration.py     # PlatformIO pre-build hook: servo_calibration.yaml -> ServoCalibration.hpp
├── include/
│   ├── config/
│   │   ├── HardwareCfg.hpp          # Baud rate, 400 kHz I2C clock, OLED & PCA9685 constants
│   │   ├── OledFaceConfig.hpp       # Auto-generated from config/oled_face.yaml (do not edit)
│   │   └── ServoCalibration.hpp     # Auto-generated from config/servo_calibration.yaml (do not edit)
│   ├── core/FaceRig.hpp             # Hardware-free 4-eye parametric rig API
│   ├── drivers/
│   │   ├── DisplayDriver.hpp        # Pure SSD1306 OLED renderer
│   │   └── ServoDriver.hpp          # Pure PCA9685 16-ch microsecond PWM driver
│   └── utils/I2cScanner.hpp         # Shared stateless 7-bit I2C bus scanner
└── src/
    ├── apps/
    │   ├── oled_test_main.cpp       # UNO OLED bring-up app + interactive Serial Monitor CLI
    │   └── servo_test_main.cpp      # UNO PCA9685 4-leg calibration CLI + crawl demo gait
    ├── core/FaceRig.cpp             # Parametric easing, clamping, auto-choreography & emotion presets
    ├── drivers/
    │   ├── DisplayDriver.cpp        # Framebuffer drawing (eyes, eyelids, catchlights, demo slides)
    │   └── ServoDriver.cpp          # PCA9685 microsecond PWM & safe per-channel clamping
    └── utils/I2cScanner.cpp         # Shared I2C bus scan & Serial report implementation
```

> **Why `build_src_filter` in `platformio.ini`?**
> Each environment explicitly lists only its required `.cpp` files so `uno_servo_test`, `uno_oled_test`, and future `[env:esp32dev]` / `[env:esp32-s3-cam]` firmware coexist cleanly without interfering with each other.

---

## 2. Hardware Wiring (Arduino UNO + 4-Pin I2C OLED)

**Unplug USB before wiring**—never hot-plug the OLED while powered.

| OLED Pin | Arduino UNO Pin | Notes |
| :--- | :--- | :--- |
| `VCC` / `VDD` | `5V` *(or `3.3V`)* | Use `5V` if the OLED PCB has a 3-pin regulator (`662K` / `3.3V–5V`); use `3.3V` if unsure. *(On ESP32 later, always use `3.3V`.)* |
| `GND` | `GND` | Common ground |
| `SDA` | `A4` *(or `SDA` near `AREF`)* | UNO hardware I2C data |
| `SCL` / `SCK` | `A5` *(or `SCL` near `AREF`)* | UNO hardware I2C clock (`SCK` on 4-pin OLEDs = `SCL`) |

---

## 3. Running in VS Code (PlatformIO)

1. **Open the PlatformIO project:**
   Click the **PlatformIO alien icon** in the VS Code Activity Bar → **PIO Home → Open Project** → select `firmware/`.
2. **Confirm the environment:**
   The bottom status bar should display `env:uno_oled_test`.
3. **Build (`✓`) → Upload (`→`) → Serial Monitor (plug icon):**
   * First build downloads the `atmelavr` toolchain and Adafruit libraries into `firmware/.pio/` (gitignored).
   * Serial Monitor opens automatically at **`115200` baud** (`monitor_speed = 115200`).
   * **Single-key input:** Click inside the Serial Monitor terminal and tap keys directly—**no `Enter` needed** (case-insensitive; `Enter` is ignored).

### Quick Troubleshooting
* **Linux serial permission denied (`/dev/ttyUSB0` or `/dev/ttyACM0`):** Run `sudo usermod -aG dialout $USER` and log out/in. If a CH340 clone disconnects immediately, remove `brltty` (`sudo apt remove brltty`).
* **`avrdude: verification error ... 0xff != ...`:** Close Serial Monitor and retry Upload (`→`). If it fails at different addresses, unplug OLED `VCC` while flashing (or use a shorter USB cable / direct PC USB port).
* **Garbled characters on line 1 of Serial Monitor:** Normal CH340/ATmega328P auto-reset noise when the port opens.

---

## 4. The 5 Demo Slides

On boot, the UNO scans the I2C bus, auto-selects `0x3C` (or `0x3D`), prints the keymap, and starts directly in **Slide 4 (Eyes-Only Auto Choreography)**.

| Slide | Name | Description |
| :---: | :--- | :--- |
| **`0`** | **I2C Bus Scan** | Displays all responding 7-bit I2C hex addresses (`0x3C`, etc.) |
| **`1`** | **Adafruit GFX Shapes** | Animated pulsing circle, rounded rectangle, triangle, and line |
| **`2`** | **Typography & Uptime** | Text sizes 1 & 2 plus live uptime counter in seconds |
| **`3`** | **Bouncing Box** | `12×12` box bouncing inside a playfield border at 25 FPS |
| **`4`** | **4-Eye Anime Spider Face** | Parametric 4-eye face with smooth transitions & emotions |

---

## 5. Serial Controls — Normal Mode (Default)

### Mode & Slide Controls
| Key | Action |
| :---: | :--- |
| **`e`** | **Eyes-Only Auto Choreography** — loops all emotions smoothly (disables Slides 0–3) |
| **`a`** | **5-Slide Auto Demo** — cycles Slides `0` → `4` every 4 seconds |
| **`0`–`4`** | **Hold Slide `N`** — jumps to Slide `0`–`4` and holds it indefinitely |
| **`m`** | **Enter Rig Studio Mode** — copies the current face into live manual per-eye control |
| **`b`** | **Blink** — plays one natural 7-frame blink on top of the current emotion |
| **`?`** | **Help** — reprints the Normal Mode keymap |

### Emotion Presets (All Held Until Changed)
Every preset uses the same `FaceState` parametric rig and smoothly eases (`~0.35 s`) from whatever was on screen before.

| Key | Emotion | Visual Description |
| :---: | :--- | :--- |
| **`n`** | **Neutral** | Crisp rounded-rectangle eyes (`100%` height) |
| **`h`** | **Happy** | Slightly taller eyes + gentle lower-lid lift |
| **`o`** | **Surprised** | Stretched tall rounded rectangles (`138%` height) |
| **`q`** | **Suspicious** | Squashed narrow rounded rectangles (`46%` height) + subtle brow + side-eye |
| **`g`** | **Angry** | Sharp inward-slanted `\ /` top edge |
| **`s`** | **Sad** | Outward-drooping `/ \` top edge + downward gaze |
| **`u`** | **Confused** | Asymmetric `o_O`: left pair shorter (`62%`), right pair taller (`122%`) |
| **`x`** | **Excited** | Animated vertical bounce + taller eyes (`118%`) |
| **`z`** | **Crazy** | Animated mismatched heights + opposite-direction orbit |
| **`f`** | **Focused** | Narrowed rectangular eyes (`60%` height) |
| **`y`** | **Sleepy** | Heavy squashed rectangles (`30%` height) + outward drowsy slant |

### Independent Gaze (Works on Top of Any Emotion)
Press any emotion key first, then steer the pupils independently—for example, **`g` then `j` `j`** = *Angry looking left*, or **`h` then `l` `l` `i`** = *Happy looking up-right*:

| Key | Gaze Action |
| :---: | :--- |
| **`i`** | Look **Up** (`-30` per tap) |
| **`k`** | Look **Down** (`+30` per tap) |
| **`j`** | Look **Left** (`-30` per tap) |
| **`l`** | Look **Right** (`+30` per tap) |
| **`c`** | **Center** gaze `(0, 0)` |

---

## 6. Serial Controls — Rig Studio Mode (`m`)

Press **`m`** from Normal Mode to freeze the current expression into an editable `FaceState` and control each eye's parameters directly. Press **`m`** again at any time to exit back to Normal Mode.

### Eye Selection (Left-to-Right on the OLED)
```text
   [ 1 ]        [ 2 ]        [ 3 ]        [ 4 ]
  Outer-L      Inner-L      Inner-R      Outer-R
  (18x24)      (28x38)      (28x38)      (18x24)
```

| Key | Selection |
| :---: | :--- |
| **`1`** / **`2`** / **`3`** / **`4`** | Select a single eye (`1`=Outer-L, `2`=Inner-L, `3`=Inner-R, `4`=Outer-R) |
| **`5`** | Select **All 4 Eyes** together *(tilts mirror automatically left vs. right)* |
| **`6`** | Select **Left Pair** (`1` and `2`) |
| **`7`** | Select **Right Pair** (`3` and `4`) |

### Live Parameter Controls (Applies to Selected Eye(s))
| Group | Keys | Effect | Step |
| :--- | :---: | :--- | :---: |
| **Eye Move** | **`t`** / **`g`** / **`f`** / **`h`** | Shift whole eye Up / Down / Left / Right | `±30` |
| **Eye Height** | **`[`** / **`]`** | Shrink / grow eye rectangle height (`15..145%`, keeps rounded corners) | `±10` |
| **Eye Reset** | **`r`** | Re-center eye position `(0, 0)` and height (`100%`) | — |
| **Sparkle** | **`v`** | Cycle catchlight style (`0` normal → `30` bright → `100` `+` star bloom) | — |
| **Pupil Move** | **`w`** / **`s`** / **`a`** / **`d`** | Move pupil Up / Down / Left / Right | `±30` |
| **Pupil Center** | **`c`** | Re-center pupil to `(0, 0)` | — |
| **Pupil Size** | **`+`** *(or `=`)* / **`-`** | Grow / shrink pupil radius | `±4` |
| **Upper Eyelid** | **`u`** / **`j`** | Close / open upper eyelid | `±10` |
| **Upper Lid Tilt** | **`i`** / **`k`** | Tilt inward (`\ /`) / outward (`/ \`) | `±20` |
| **Lower Eyelid** | **`o`** / **`l`** | Close / open lower eyelid | `±10` |
| **Lower Lid Tilt** | **`,`** / **`.`** | Tilt inward / outward | `±20` |
| **Tools** | **`p`** | **Print** all 4 eyes' exact values to Serial | — |
| | **`0`** | **Reset** selected eye(s) to Neutral defaults | — |
| | **`b`** | Trigger a **Blink** over your custom pose | — |
| | **`m`** / **`?`** | **Exit** Rig Studio / Reprint Rig Studio help | — |

---

## 7. Pre-Build YAML Configuration & Parametric Rig Reference

Edit [`config/oled_face.yaml`](../config/oled_face.yaml) before flashing—PlatformIO automatically runs `scripts/gen_oled_config.py` to regenerate `OledFaceConfig.hpp`:
* **`startup.mode`:** `eyes_auto` | `slide_demo` | `hold_mood` | `rig_studio`
* **`startup.default_mood`:** Initial mood when `mode: hold_mood` or `rig_studio`
* **`startup.show_pupils`:** `false` = solid rounded rectangles with whole-face screen-shift gaze + perspective height boost; `true` = rectangular eyes with pupils & catchlights inside
* **`geometry` & `moods`:** Tune rectangle `w`, `h`, corner radius `r`, gaze travel (`px`), perspective %, easing divisor, and every mood preset without editing C++.

Every eye is defined by 11 fixed-point (`int8_t` / `uint8_t`) parameters in `EyeState` ([FaceRig.hpp](include/core/FaceRig.hpp)):

| Field | Range | Default | Notes |
| :--- | :---: | :---: | :--- |
| `eye_dx`, `eye_dy` | `-100 .. +100` | `0` | Whole-eye shift (clamped safely inside `128×64`) |
| `height_scale` | `15 .. 145` | `100` | Rectangle height % (Surprised `138`, Suspicious `46`, Sleepy `30`; preserves rounded corners) |
| `pupil_x`, `pupil_y` | `-100 .. +100` | `0` | Unit-disk clamped & scaled to `(half_size - pupil_r - 2 px)` so pupils never exit the eye |
| `pupil_scale` | `15 .. 65` | `30` | Pupil radius as a % of eye width |
| `top_close` | `0 .. 100` | `0` | `0` = open, `100` = closed to midline |
| `top_tilt` | `-100 .. +100` | `0` | `+100` = inward (`\ /` angry), `-100` = outward (`/ \` sad) |
| `bot_close` | `0 .. 100` | `0` | `0` = open, `100` = closed to midline |
| `bot_tilt` | `-100 .. +100` | `0` | `+100` / `-100` tilts the lower lid inward / outward |
| `sparkle` | `0 .. 100` | `0` | `0` = normal catchlight, `30` = bright, `40..100` = smooth `+` star bloom |

### Workflow: Inventing & Saving a New Emotion
1. Press **`m`** to enter Rig Studio Mode.
2. Sculpt the expression using `1`–`7` + the eye/pupil/eyelid keys until it looks great on the OLED.
3. Press **`p`** to print the exact `FaceState` numbers to the Serial Monitor:
   ```text
   --- FaceState (edx, edy, h, px, py, scale, topC, topT, botC, botT, spk) ---
     Eye 1: {0, -15, 108, 0, -15, 38, 0, 0, 22, 0, 30}
     ...
   ```
4. Paste your tuned values directly into [`config/oled_face.yaml`](../config/oled_face.yaml) under `moods:` and rebuild.

---

## 8. Arduino UNO + PCA9685 12-Servo Calibration CLI (`env:uno_servo_test`)

Select **`env:uno_servo_test`** in the VS Code PlatformIO status bar, then **Build (`✓`) → Upload (`→`) → Serial Monitor (`115200` baud)**.

### Hardware Wiring & 4×4 PCA9685 Bank Map
* **Logic (4 wires to UNO):** `PCA GND → UNO GND`, `PCA VCC → UNO 5V`, `PCA SDA → UNO A4`, `PCA SCL → UNO A5`. Leave `PCA OE` and side `V+` disconnected.
* **Servo Power:** Feed **`5.00 V`** from the tuned `XL4015` buck (plus `100 nF` ceramic cap) into the `PCA9685` green `V+`/`GND` terminal block. *(Never connect `12 V` directly to `V+`!)*
* **4×4 Bank Layout (1 bank of 4 channels per leg; `CH3, 7, 11, 15` unused):**

| Leg | Alias | `J1` (Body) | `J2` (Coxa/Femur) | `J3` (Tibia) | Unused |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Leg 1** | `fl` | `CH00` | `CH01` | `CH02` | `CH03` |
| **Leg 2** | `rl` | `CH04` | `CH05` | `CH06` | `CH07` |
| **Leg 3** | `fr` | `CH08` | `CH09` | `CH10` | `CH11` |
| **Leg 4** | `rr` | `CH12` | `CH13` | `CH14` | `CH15` |

### Boot Behavior & YAML Calibration Workflow
1. On boot, the UNO scans the I2C bus (`0x40`), initializes the `PCA9685` at `50 Hz`, and moves all 12 servos to their calibrated standing `neutral_us` values from [`config/servo_calibration.yaml`](../config/servo_calibration.yaml).
2. Whenever you edit [`config/servo_calibration.yaml`](../config/servo_calibration.yaml) (`min_us`, `neutral_us`, `max_us`, `dir_sign`) and rebuild in PlatformIO, `scripts/gen_servo_calibration.py` automatically validates the bounds and regenerates `include/config/ServoCalibration.hpp`.

### Serial Commands (`115200` baud, press `Enter` after commands except `↑`/`↓`)

| Command | Example | Action |
| :--- | :--- | :--- |
| **`a <leg> <j> <deg>`** | `a 1 2 -35` or `a fl 3 115` | Set joint angle in **degrees** using the 3-point YAML calibration (clamped to `[min_us..max_us]`) |
| **`ik <leg> <x> <y> <z>`** | `ik 1 75 0 -60` | Move foot tip to `(x, y, z)` mm in local shoulder frame $\mathcal{F}_{0,i}$ via analytic elbow-up IK |
| **`s <leg> <j> <us>`** | `s 1 2 1650` or `s fl 2 1650` | Set raw joint pulse width in microseconds (clamped unless unclamped) |
| **`sel <leg> <j>`** | `sel 2 3` | Select active leg (`1–4` or `fl/rl/fr/rr`) and joint (`1–3` or `j1–j3`) |
| **`↑` / `↓` arrows** | *(tap or hold, no Enter)* | **Joint mode:** `+1 / -1 µs` fine nudge · **Gait mode:** faster/slower cycle period · **Spread mode:** open/close legs (`±2%`) |
| **`+<val>` / `-<val>`** | `+25`, `-50` | Coarse nudge (`±us` in Joint mode; `±%` in Spread mode) |
| **`n [leg [j]]`** | `n`, `n 1`, `n 1 2` | Move all 12, one leg, or one joint to calibrated standing `stand_deg` |
| **`zero [leg [j]]`** | `zero`, `zero 1` | Move all 12, one leg, or one joint to stretched **`0°`** (`zero_us`) pose |
| **`off [leg [j]]`** | `off`, `off 1`, `off 1 2` | Relax PWM (0% output / no torque) on all 12, one leg, or one joint |
| **`gait [crawl\|trot\|off]`** | `gait`, `gait trot`, `stop` | Velocity-driven IK **Crawl** (with CM sway) or **Trot** gait; `↑`/`↓` tunes cycle period live |
| **`fwd\|back\|left\|right\|turnl\|turnr`** | `fwd`, `turnl` | Preset IK walking directions (starts gait automatically) |
| **`vel <vx> <vy> <wz>`** | `vel 40 0 0`, `vel 0 0 35` | Custom body velocity in `mm/s`, `mm/s`, `deg/s` |
| **`spread [leg\|all\|off]`** | `spread`, `spread 1`, `spread fl`, `stop` | Open (`↑`) / close (`↓`) all 4 legs or a single leg (`J2` + `J3`) smoothly from `-100%` to `+100%` within each joint's YAML `[min_us..max_us]` (aliases: `fold`, `open`) |
| **`unclamp [leg j\|all]`** | `unclamp`, `unclamp 1 2` | Bypass all `µs` limits on the selected joint (or specific joint / all) for limit discovery |
| **`clamp [leg j\|all]`** | `clamp`, `clamp all` | Re-enable YAML `[min_us..max_us]` limits on the selected joint (or specific joint / all) |
| **`p`** / **`?`** | `p`, `?` | Print all 4 legs / 12 joints with active `µs` & limits / reprint help menu |
