# Spider Quadruped — Firmware & OLED Bring-Up Guide

PlatformIO firmware workspace for the 12-DoF Quadruped Spider Robot.
Currently configured with a standalone **Arduino UNO + 0.96" I2C OLED (`SSD1306`)** bring-up environment (`env:uno_oled_test`) for testing the display, I2C bus, and the 4-eye parametric anime face rig before moving to the ESP32.

---

## 1. Project Layout

```text
firmware/
├── platformio.ini                   # Build environments, board config, and library dependencies
├── README.md                        # This guide
├── include/
│   ├── config/HardwareCfg.hpp       # Baud rate, 400 kHz I2C clock, OLED size & addresses (0x3C/0x3D)
│   ├── core/FaceRig.hpp             # Hardware-free 4-eye parametric rig API (moods, gaze, smoothing, blink)
│   ├── drivers/DisplayDriver.hpp    # Pure SSD1306 OLED renderer (draws FaceState & bring-up slides)
│   └── utils/I2cScanner.hpp         # Stateless 7-bit I2C bus scanner
└── src/
    ├── apps/oled_test_main.cpp      # UNO OLED bring-up app + interactive Serial Monitor CLI
    ├── core/FaceRig.cpp             # Parametric easing, clamping, auto-choreography & emotion presets
    ├── drivers/DisplayDriver.cpp    # Framebuffer drawing (eyes, eyelids, catchlights, demo slides)
    └── utils/I2cScanner.cpp         # I2C bus scan & Serial report implementation
```

> **Why `build_src_filter` in `platformio.ini`?**
> `[env:uno_oled_test]` explicitly lists only the 3 `.cpp` files above. When `[env:esp32dev]` is added later with `src/main.cpp` and servo/IMU/micro-ROS drivers, both environments coexist cleanly in `firmware/` without interfering with each other.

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
| **`n`** | **Neutral** | Wide open anime ovals, centered pupils, double catchlights |
| **`h`** | **Happy** | Larger uplifted pupils + gentle lower-lid lift (pupils stay fully visible) |
| **`g`** | **Angry** | Sharp inward-slanted `\ /` upper eyelids + narrowed pupils |
| **`s`** | **Sad** | Outward-drooping `/ \` upper eyelids + downward gaze + bright catchlight |
| **`u`** | **Confused** | Asymmetric `o_O`: left pair half-lidded with small pupils, right pair wide with large pupils |
| **`x`** | **Excited** | Animated vertical bounce + pulsing 4-point star sparkles (`✦`) inside pupils |
| **`z`** | **Crazy** | Animated mismatched googly pupils orbiting in opposite directions |
| **`f`** | **Focused** | Flat lowered upper eyelids + slight lower-lid squint |
| **`y`** | **Sleepy** | Heavy drooping upper lids (`78%`), slight outward drowsy slant, low relaxed eyes |
| **`q`** | **Suspicious** | Narrow top+bottom squint + skeptical asymmetric brow + side-eye gaze |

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
| **Eye Move** | **`t`** / **`g`** / **`f`** / **`h`** | Shift whole eye Up / Down / Left / Right (collision-free) | `±35` |
| **Eye Center** | **`r`** | Re-center whole eye position `(0, 0)` | — |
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

## 7. Parametric Rig Reference & Saving New Presets

Every eye is defined by 10 fixed-point (`int8_t` / `uint8_t`) parameters in `EyeState` ([FaceRig.hpp](include/core/FaceRig.hpp)):

| Field | Range | Default | Notes |
| :--- | :---: | :---: | :--- |
| `eye_dx`, `eye_dy` | `-100 .. +100` | `0` | Whole-eye shift clamped to collision-free safe zones (`±3 px` X, `±7..10 px` Y) |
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
   --- FaceState (edx, edy, px, py, scale, topC, topT, botC, botT, spk) ---
     Eye 1: {0, 0, 0, -15, 37, 0, 0, 25, 0, 1}
     ...
   ```
4. Add a new `EyeMood` entry in [FaceRig.hpp](include/core/FaceRig.hpp) and paste those numbers into `FaceRig::buildMoodFace()` in [FaceRig.cpp](src/core/FaceRig.cpp).
