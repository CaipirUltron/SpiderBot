# Lesson 3: Hardware Drivers & Third-Party Libraries

This lesson explains **Layer 2 (`drivers/`)**: why we wrap vendor libraries inside our own adapter classes (`DisplayDriver` and `ServoDriver`), how dependency injection (`TwoWire& wire`) keeps drivers bus-agnostic, and how the three Adafruit dependency libraries work under the hood.

---

## 1. Why Wrap Libraries in Driver Adapters?

Instead of scattering `Adafruit_SSD1306` or `Adafruit_PWMServoDriver` calls directly inside `oled_test_main.cpp` and `servo_test_main.cpp`, we isolate each piece of hardware inside a thin adapter class:

* **Single Responsibility:** The app decides *what* to draw or *where* to move; the driver knows *how* to talk to the chip.
* **Dependency Injection (`TwoWire& wire`):** Passing `Wire` by reference into both `DisplayDriver(cfg, Wire)` and `ServoDriver(cfg, Wire)` means they work identically on UNO (`Wire` = A4/A5) and on ESP32-S3 (`Wire` or `Wire1` on custom GPIO pins) without modifying the driver.
* **Safe State Caching & Guard Rails:** Every driver tracks `m_ready` so calling methods after a failed `init()` never crashes or hangs the I2C bus, and `ServoDriver` caches the last commanded pulse width per channel so the CLI can read it back without querying hardware registers.

---

## 2. `DisplayDriver` + `Adafruit_SSD1306` + `Adafruit_GFX`

**Files:** [`firmware/include/drivers/DisplayDriver.hpp`](../include/drivers/DisplayDriver.hpp) & [`firmware/src/drivers/DisplayDriver.cpp`](../src/drivers/DisplayDriver.cpp)

### Dependency Libraries (in `platformio.ini`)
1. **`adafruit/Adafruit GFX Library@^1.11.11`** — Hardware-agnostic 2D graphics engine.
   * Defines an abstract base class `Adafruit_GFX` with one pure virtual method: `drawPixel(x, y, color)`.
   * Every high-level primitive (`fillRoundRect`, `fillCircle`, `fillTriangle`, `drawFastHLine`, `print` bitmap text) is implemented once inside `Adafruit_GFX` on top of `drawPixel`.
   * *Why it matters:* If you ever switch from an SSD1306 monochrome OLED to an ST7789 color TFT, all drawing primitives keep the exact same API!
2. **`adafruit/Adafruit SSD1306@^2.5.13`** — Hardware driver for the Solomon Systech SSD1306 OLED controller (inherits from `Adafruit_GFX`).
   * **1 KB Monochrome Framebuffer:** `128 × 64` pixels ÷ `8 bits/byte` = **`1,024 bytes`** allocated in SRAM on `begin()`. That's **half of an Arduino UNO's entire 2 KB SRAM!**
   * **Two-Step Rendering (`draw*` → `display()`):** Drawing calls only flip bits in the local RAM buffer (fast, zero I2C traffic). Calling `m_oled.display()` blasts all 1,024 bytes over 400 kHz I2C in one burst (~22 ms on UNO), preventing flicker and tearing.
   * **Internal Charge Pump (`SSD1306_SWITCHCAPVCC`):** OLED pixels need ~7–9 V to illuminate. Passing `SSD1306_SWITCHCAPVCC` to `m_oled.begin()` turns on the SSD1306's internal switched-capacitor boost converter so it runs directly from `3.3 V` or `5 V` `VCC`.
   * *Transitive dependency:* PlatformIO automatically installs `Adafruit BusIO` alongside `Adafruit SSD1306` to abstract I2C/SPI register transfers.

### Inner Workings of `DisplayDriver`
* **4-Eye Parametric Layout (`kAnimeEyes[4]`):**
  Defines 4 asymmetric spider eyes across the `128×64` canvas (two smaller outer eyes `18×24` at `x=15, 113` and two large inner eyes `28×38` at `x=46, 82`). Each eye stores its own collision-free shift envelope (`max_dx = 3 px`, `max_dy = 7..10 px`) so neighboring eyes never collide even at extreme `±100%` shifts.
* **Pupil & Catchlight Rendering (`drawSingleEye`):**
  1. Draws the white rounded eyeball (`fillRoundRect`).
  2. Computes pupil radius (`pupil_scale %` of eye width) and bounds pupil offset inside `(half_size - pupil_r - 2 px)` so the black pupil never clips outside the eyeball.
  3. Draws white anime catchlights (or a pulsing `+` 4-point star sparkle via `drawStarSparkle` when `sparkle >= 40`).
* **Eyelid Triangle Masking (`drawTopLid` / `drawBotLid`):**
  Instead of complex polygon clipping, each eyelid is drawn as **two filled black triangles** (`fillTriangle`) forming a trapezoid from the top (or bottom) edge down to `(left, y_left)` and `(right, y_right)`:
  * `close_v` (`0..100%`) moves the eyelid baseline toward the eye midline.
  * `tilt_v` (`-100..+100`) slopes the eyelid inward (`\ /` for Angry) or outward (`/ \` for Sad), automatically mirrored between `is_left == true` and `is_left == false`!
  * During full blink (`blink_lvl >= 4`), a crisp horizontal white slit line (`drawFastHLine`) is drawn across the closed eye.
* **Bring-Up Diagnostic Slides:** `drawScanSummary()`, `drawShapesDemo()`, `drawTextDemo()`, and `drawBouncingBox()` provide instant hardware self-tests without touching `FaceRig`.

---

## 3. `ServoDriver` + `Adafruit_PWMServoDriver` (PCA9685)

**Files:** [`firmware/include/drivers/ServoDriver.hpp`](../include/drivers/ServoDriver.hpp) & [`firmware/src/drivers/ServoDriver.cpp`](../src/drivers/ServoDriver.cpp)

### Dependency Library (in `platformio.ini`)
* **`adafruit/Adafruit PWM Servo Driver Library@^3.0.2`** — I2C driver for the NXP **PCA9685** 16-channel, 12-bit PWM controller.

### How the PCA9685 Works Internally
An Arduino UNO only has 6 hardware PWM pins (and software `Servo.h` steals Timer1 and jitters under interrupts). The **PCA9685** offloads all 16 channels onto a dedicated I2C chip:
1. **Free-Running 12-Bit Counter (`0..4095`):** Every channel has an `ON` tick and an `OFF` tick register (`LEDn_ON`, `LEDn_OFF`). The pin goes HIGH at `ON` and LOW at `OFF`.
2. **50 Hz Servo Frequency (`setPWMFreq(50)`):**
   The PCA9685 divides its internal `25 MHz` oscillator (`setOscillatorFrequency(25000000UL)`) by a hardware `PRESCALE` register so the 4096-tick cycle repeats every **`20,000 µs` (`50 Hz`)**. Each tick is:
   $$\frac{20{,}000\text{ }\mu\text{s}}{4096\text{ ticks}} \approx 4.88\text{ }\mu\text{s/tick}$$
3. **Microsecond Pulses (`writeMicroseconds(ch, us)`):** Converts microseconds directly into the nearest 12-bit `OFF` tick count (with `ON = 0`) and writes the 4 channel registers over 400 kHz I2C.
4. **Hardware Torque Cut (`setPWM(ch, 0, 4096)`):** Bit 12 (`4096`) of `LEDn_OFF_H` is the PCA9685's special **`FULL_OFF`** flag. Setting `off = 4096` drives the PWM pin strictly `0 V` (0% duty), causing hobby servos to immediately **de-energize their motor H-bridge and relax torque**—used by our `off` command and on `init()`.

### Inner Workings of `ServoDriver`
* **Per-Channel State Cache:** Stores `m_pulse_us[16]` and `m_active[16]` in 48 bytes of SRAM so the CLI can display live telemetry (`p`) and compute relative nudges (`+25`, `↑`/`↓`) instantly.
* **Two-Layer Safety Clamping:**
  `setPulseUs(uint8_t ch, uint16_t pulse_us, uint16_t* applied_us, bool clamp = true)` enforces `[m_cfg.min_us, m_cfg.max_us]` (`[200, 3000] µs`) by default, while letting the calibration CLI explicitly pass `clamp = false` for a single unclamped joint when discovering raw mechanical stops.
* **Boot Safety:** `init()` calls `setAllOff()` immediately after configuring the 50 Hz prescaler so no channel outputs a stale register value from before a soft reset.

---

## 4. Library Documentation Links
* **Adafruit GFX Library Guide:** https://learn.adafruit.com/adafruit-gfx-graphics-library
* **Adafruit SSD1306 GitHub & Docs:** https://github.com/adafruit/Adafruit_SSD1306
* **Adafruit 16-Channel PCA9685 Guide:** https://learn.adafruit.com/16-channel-pwm-servo-driver
* **NXP PCA9685 Official Datasheet:** https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf
