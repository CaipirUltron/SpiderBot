# Lesson 5: Bring-Up Applications & Non-Blocking Serial CLIs

This lesson explains **Layer 4 (`src/apps/`)**: how both Arduino UNO bring-up applications tie together Layer 1–3 modules inside a responsive, non-blocking `millis()` superloop without ever freezing Serial input.

---

## 1. The Non-Blocking `millis()` Superloop Pattern

In beginner Arduino sketches, people often write `delay(500)` inside `loop()`. While `delay()` runs, the CPU ignores Serial commands, misses arrow keys, and cannot update gaits or animations smoothly.

Both of our apps use **non-blocking `millis()` scheduling**:
```cpp
void loop() {
    pollSerial();            // Runs thousands of times per second — instant key response!
    updateTask(millis());    // Only executes its math/I2C write when (now - last) >= period_ms
}
```
* In `oled_test_main.cpp`, `FaceRig` + OLED refresh runs every `40 ms` (`25 FPS`) and slides cycle every `4000 ms`, while Serial keys respond instantaneously.
* In `servo_test_main.cpp`, `GaitEngine` + PCA9685 updates run every `20 ms` (`50 Hz`), while Serial commands and `↑`/`↓` speed adjustments respond instantaneously.

---

## 2. `oled_test_main.cpp` — OLED Bring-Up & Rig Studio App

**File:** [`firmware/src/apps/oled_test_main.cpp`](../src/apps/oled_test_main.cpp) (`[env:uno_oled_test]`)

### Boot Sequence (`setup()`)
1. Starts Serial (`115200` baud) and I2C (`400 kHz` + `3000 µs` bus timeout).
2. Calls `I2cScanner::scanBus(Wire)` and `I2cScanner::printReport(g_scan, Serial)`.
3. Auto-detects `0x3C` or `0x3D` (`pickOledAddr`), initializes `DisplayDriver`, prints the Normal Mode menu, and enters **Slide 4 (4-Eye Spider Face)**.

### Key Design Techniques
* **Single-Key Input (No `Enter` Required):** `handleKey()` reads raw characters immediately, lowercases them, and ignores `\r`/`\n`, making emotion switching (`n`, `h`, `g`, `s`, `x`, `z`, ...) and gaze nudging (`i/j/k/l/c`) feel like a live game controller.
* **4-Bit Eye Selection Bitmask (`g_eye_mask`):**
  In **Rig Studio Mode (`m`)**, keys `1`–`7` set a 4-bit mask (`0x01`..`0x08` for individual eyes, `0x0F` for all 4, `0x03` for Left pair, `0x0C` for Right pair). `applyRigDelta()` loops over bits `0..3` and applies parameter tweaks (`eye_dx/dy`, `pupil_x/y/scale`, `top/bot_close`, `top/bot_tilt`) to every selected eye in one unified function—zero duplicated cases!
* **Power/I2C Optimization (`needsFrameUpdate()`):** When holding a static emotion that has finished easing (`g_rig.needsUpdate() == false`), `loop()` skips redundant 1 KB I2C transfers completely until the next key press.

---

## 3. `servo_test_main.cpp` — 4-Leg Calibration, IK & Gait CLI

**File:** [`firmware/src/apps/servo_test_main.cpp`](../src/apps/servo_test_main.cpp) (`[env:uno_servo_test]`)

### Boot Sequence (`setup()`)
1. Starts Serial (`115200` baud) and I2C (`400 kHz` + `3000 µs` timeout).
2. Runs the shared `I2cScanner` and verifies `PCA9685` responds at `0x40` (fails fast with wiring hints if missing).
3. Initializes `ServoDriver` (50 Hz, all channels off), configures `GaitEngine` from the auto-generated `ServoCalibration` geometry constants (`kL1M..kCrawlSwayM`, 4 `LegMount` transforms with $\psi = +90^\circ, +90^\circ, -90^\circ, -90^\circ$).
4. Calls `moveAllStand()` to move all 12 servos simultaneously to their calibrated `stand_deg` standing pose, then prints the CLI menu.

### Mode State Machine (`CliMode`)
A single `enum class CliMode : uint8_t { Joint, Gait, Spread }` controls how **`↑` / `↓` arrows** and **`+`/`-`** behave:

| Active Mode | Entered By | `↑` Arrow | `↓` Arrow | Exited By |
| :--- | :--- | :--- | :--- | :--- |
| **`Joint`** *(default)* | Boot, `sel`, `s`, `a`, `ik`, `n`, `zero`, `off` | `+1 µs` on selected joint | `-1 µs` on selected joint | `gait`, `spread` |
| **`Gait`** | `gait [crawl\|trot]`, `fwd/back/left/right/turnl/turnr`, `vel` | Faster (`-speed_step_ms`) | Slower (`+speed_step_ms`) | `stop`, `gait off`, any joint cmd |
| **`Spread`** | `spread [leg\|all]` (`fold`/`open`) | Open legs (`+2%`, toward Up) | Close legs (`-2%`, toward belly) | `stop`, `spread off`, any joint cmd |

### ANSI Escape Sequence Decoder & Zero-Heap Serial Parser (`pollSerial()`)
1. **Live Arrow Keys Without Pressing Enter:**
   Terminal emulators send 3 bytes for arrow keys: `0x1B` (`ESC`) → `'['` → `'A'` (Up) or `'B'` (Down). A 3-state machine (`EscState::None → GotEsc → GotBracket`) intercepts these bytes immediately without ever putting them in the command line buffer.
2. **Clean Echo & Backspace Handling:**
   With `monitor_echo = no` in `platformio.ini`, `pollSerial()` echoes only printable ASCII (`0x20..0x7E`), erases cleanly on Backspace (`0x08`) / Delete (`0x7F`) via `\b \b`, and drops stray control bytes.
3. **Single-Line Console Hygiene (`\r\033[K`):**
   Live feedback (`[FINE]`, `[GAIT]`, `[SPREAD]`) overwrites the current line in-place using carriage return (`\r`) + ANSI clear-to-EOL (`\033[K`), and calls `finishInlineLine()` before printing any new discrete command output—keeping the terminal spotless even if you hold `↑` for 5 seconds.
4. **Zero-Heap Command Parsing (`processLine()`):**
   Uses a fixed `char g_line[48]` buffer + `strtok()`, `strcmp()`, `atoi()`, `atol()`, and `atof()`—zero dynamic `malloc`/`String` allocations, keeping AVR SRAM rock-solid.

### Piecewise-Linear Angle ↔ Pulse Conversion (`degToUs` / `usToDeg`)
```cpp
uint16_t degToUs(const JointCalCfg& cal, float deg, bool clamp_limits) {
    float slope = (deg >= 0.0f) ? cal.slope_pos : cal.slope_neg;
    int32_t pulse = static_cast<int32_t>(cal.zero_us + slope * deg + 0.5f);
    if (clamp_limits) pulse = constrain(pulse, cal.min_us, cal.max_us);
    return static_cast<uint16_t>(pulse);
}
```
* Every high-level command (`a`, `ik`, `n`, `zero`, `gait`, `spread`) works purely in **physical degrees** and converts through `degToUs()` using each servo's exact measured slopes.
* Every status line (`p`, `[SET]`, `[FINE]`) uses the inverse `usToDeg()` so you always see both raw **`µs`** and physical **`deg`** side-by-side!
* Per-joint **`unclamp`** (`g_unclamped[4][3]`) lets you bypass `[min_us..max_us]` on **one specific joint** during calibration while keeping the other 11 joints safely clamped.

---

## 4. Next Step: Migrating to ESP32 + micro-ROS
Because all core logic (`FaceRig`, `LegKinematics`, `GaitEngine`) and drivers (`DisplayDriver`, `ServoDriver`) are already modular and bus-injected, moving to Phase 1 (`[env:esp32dev]`) only requires:
1. Adding `[env:esp32dev]` in `platformio.ini` (`platform = espressif32`, `board = esp32dev`).
2. Writing a new `src/apps/esp32_main.cpp` that instantiates the **exact same** `DisplayDriver`, `ServoDriver`, `FaceRig`, `LegKinematics`, and `GaitEngine` classes, feeding `GaitEngine::setTwist()` from ROS 2 `/cmd_vel` instead of Serial Monitor!
