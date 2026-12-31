# Lesson 2: Configuration, YAML Code-Gen Pipeline & Shared I2C Utilities

This lesson covers Layer 1 of the firmware: how hardware constants are centralized, how a **single YAML file** safely drives both C++ firmware and future ROS 2 nodes without duplication, and how the shared **I2C Bus Scanner** discovers peripherals on boot.

---

## 1. `HardwareCfg.hpp` — Central Hardware Constants

**File:** [`firmware/include/config/HardwareCfg.hpp`](../include/config/HardwareCfg.hpp)

### What Problem It Solves
Hardcoding magic numbers like `0x3C`, `0x40`, `115200`, or `400000` across multiple `.cpp` files leads to silent mismatches (e.g., one file expecting `9600` baud while another uses `115200`). `HardwareCfg` puts all compile-time bus and hardware invariants into a single `constexpr` namespace (consuming **zero bytes of SRAM** because `constexpr` values are substituted at compile time):

| Constant | Value | Meaning |
| :--- | :---: | :--- |
| `kSerialBaud` | `115200UL` | UART baud rate (must match `monitor_speed` in `platformio.ini`) |
| `kI2cFreq` | `400000UL` | 400 kHz I2C Fast Mode clock (updates all 12 PCA9685 channels in `< 1.5 ms`) |
| `kOledWidth` / `kOledHeight` | `128` / `64` | SSD1306 display resolution in pixels |
| `kOledReset` | `-1` | No hardware reset pin wired (`-1` tells Adafruit_SSD1306 to share MCU reset) |
| `kOledAddr` / `kOledAltAddr` | `0x3C` / `0x3D` | Primary and alternate 7-bit I2C addresses of 0.96" OLED modules |
| `kPcaAddr` | `0x40` | Default 7-bit I2C address of PCA9685 (all address jumpers open) |
| `kPcaChannels` | `16` | Total hardware PWM channels on PCA9685 (`0..15`) |
| `kLegCount` / `kJointCount` | `4` / `3` | 4 legs × 3 DoF/leg = 12 actuators |
| `kBankStride` | `4` | 4-channel bank stride on the PCA9685 physical connector layout |
| `kServoFreq` / `kPcaOsc` | `50` Hz / `25 MHz` | Standard hobby servo 20 ms PWM period & PCA9685 internal clock |
| `kPulseMin` / `kPulseMax` | `200` / `3000` µs | Global driver hard safety ceiling (accommodates wide-range SG90 clones) |

### The 4×4 PCA9685 Bank Mapping Helper
```cpp
constexpr uint8_t servoChannel(uint8_t leg_idx, uint8_t joint_idx) {
    return static_cast<uint8_t>(leg_idx * kBankStride + joint_idx);
}
```
The PCA9685 breakout physically groups its 16 3-pin headers into **4 blocks of 4**. Assigning one block per leg (`Leg 1 FL = 0..2`, `Leg 2 RL = 4..6`, `Leg 3 FR = 8..10`, `Leg 4 RR = 12..14`, leaving `3, 7, 11, 15` unconnected) makes physical wiring impossible to confuse and gives a clean $O(1)$ index mapping.

---

## 2. Single-Source-of-Truth YAML → C++ Calibration Pipeline

**Files:**
* [`config/servo_calibration.yaml`](../../config/servo_calibration.yaml) *(Human-edited master config)*
* [`firmware/scripts/gen_servo_calibration.py`](../scripts/gen_servo_calibration.py) *(PlatformIO `pre:` build script)*
* [`firmware/include/config/ServoCalibration.hpp`](../include/config/ServoCalibration.hpp) *(Auto-generated C++ header)*

### What Problem It Solves
1. **SG90 Servo Clone Variance:** Identical SG90 servos from the same pack often differ by **30–40%** in pulse-width gain (`µs/deg`) and have different zero offsets depending on horn spline alignment.
2. **Embedded Microcontrollers Cannot Read Host YAML Files at Runtime:** An Arduino UNO has no filesystem and cannot parse YAML in 2 KB SRAM, yet humans and ROS 2 nodes love editing YAML.
3. **Strict DRY (Don't Repeat Yourself):** Rather than manually copying 12 rows of numbers from YAML into C++ (and inevitably introducing typos), PlatformIO executes `gen_servo_calibration.py` automatically **before** every compile.

### How `gen_servo_calibration.py` Works Internally

1. **SCons Integration (`Import("env")`):**
   ```python
   try:
       Import("env")              # Provided automatically when run by PlatformIO/SCons
       pio_dir = Path(env["PROJECT_DIR"])
       generate(pio_dir.parent)
   except NameError:              # Allows running standalone: python3 firmware/scripts/gen_servo_calibration.py
       generate(Path(__file__).resolve().parents[2])
   ```
2. **Zero-Dependency YAML Parser (`parseSimpleYaml`):**
   * Uses `yaml.safe_load()` if `PyYAML` is installed, and falls back to a lightweight pure-stdlib parser supporting indentation blocks, inline `{ key: val }` flow maps, `[a, b]` lists, `null`, `int`, and `float`. This guarantees PlatformIO's embedded Python never fails due to a missing pip package.
3. **3-Point Piecewise-Linear Slope Computation (No Manual `dir_sign` Required):**
   For each joint, you measure up to 3 physical reference points:
   * `zero_us`: pulse width at `0°` (leg stretched horizontally flat)
   * `neg: [deg_neg, us_neg]`: e.g. `[-90, 1000]` (or `[-30, 750]` if chassis stops earlier, or `null`)
   * `pos: [deg_pos, us_pos]`: e.g. `[+90, 2000]` (or `[+20, 2500]`, or `null`)

   The script computes **signed slopes** in `µs/deg`:
   $$\text{slope\_neg} = \frac{\text{zero\_us} - \text{us\_neg}}{-\text{deg\_neg}}, \qquad \text{slope\_pos} = \frac{\text{us\_pos} - \text{zero\_us}}{\text{deg\_pos}}$$
   * If `us_pos < zero_us`, the slope is **automatically negative** (inverted servo direction!).
   * If one side is `null`, the other side's slope is mirrored automatically.
   * Using separate `slope_neg` and `slope_pos` cancels out potentiometer asymmetry between the negative and positive halves of cheap servos.
4. **Fail-Fast Validation (Before Flash):**
   The build immediately aborts with a clear `ValueError` if:
   * Any channel is outside `0..15` or duplicated across two joints.
   * `neg → zero_us → pos` is **non-monotonic** (e.g., goes up then down — catches inverted/placeholder typos instantly!).
   * Any pulse lies outside `[hard_min_us, hard_max_us]`.
   * Gait period bounds violate `200 <= min_period_ms <= default_period_ms <= max_period_ms <= 60000`.
5. **Smart Write (Rebuild-Friendly):**
   The script compares the rendered C++ string against the existing `ServoCalibration.hpp` and **only writes to disk if content actually changed**, preventing unnecessary recompiles.

---

## 3. `I2cScanner` — Shared Stateless I2C Bus Discovery

**Files:** [`firmware/include/utils/I2cScanner.hpp`](../include/utils/I2cScanner.hpp) & [`firmware/src/utils/I2cScanner.cpp`](../src/utils/I2cScanner.cpp)

### What Problem It Solves
I2C wiring mistakes (swapped `SDA`/`SCL`, missing `GND`, wrong `VCC`, or an OLED strapped to `0x3D` instead of `0x3C`) are the #1 bring-up failure mode. Rather than duplicating scanner code in `oled_test_main.cpp` and `servo_test_main.cpp`, both apps share `I2cScanner` via `build_src_filter`.

### How I2C Scanning Works Internally
1. **Valid 7-Bit Address Range (`0x08..0x77`):** Addresses `0x00..0x07` and `0x78..0x7F` are reserved by the I2C specification (general call, 10-bit addressing, etc.).
2. **ACK Probing:**
   ```cpp
   for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
       wire.beginTransmission(addr);
       uint8_t err = wire.endTransmission();
       if (err == 0 && res.count < I2cScanResult::kMaxDevices) {
           res.addrs[res.count++] = addr;
       }
   }
   ```
   `endTransmission()` puts the 7-bit address + Write bit onto `SDA` and checks whether any device pulls `SDA` LOW on the 9th clock pulse (**ACK**). A return value of `0` means a device acknowledged that address.
3. **Why `Wire.setWireTimeout(3000, true)` Matters:**
   On AVR hardware I2C, if `SDA` or `SCL` is accidentally shorted to `GND`, `Wire.endTransmission()` can hang forever inside a hardware polling loop. Enabling a `3000 µs` timeout with auto-reset (`true`) prevents a wiring fault from freezing the MCU.
4. **Clean Value-Type Return (`I2cScanResult`):**
   Returns a tiny 17-byte struct (`uint8_t addrs[16]` + `uint8_t count`) with a `contains(uint8_t addr)` helper—zero heap allocation, usable by both `Serial` (`printReport`) and the OLED (`drawScanSummary`).
