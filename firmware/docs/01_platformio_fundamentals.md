# Lesson 1: PlatformIO Fundamentals & `platformio.ini` Deep Dive

This lesson introduces **PlatformIO** from scratch—starting with a minimal "Hello World" project, dissecting every line of this repository's [`firmware/platformio.ini`](../platformio.ini), explaining how PlatformIO builds and links C++ code for microcontrollers, and listing the best official web resources to go deeper.

---

## 1. What Is PlatformIO (and Why Use It Instead of Arduino IDE)?

**PlatformIO** is a professional, cross-platform build system, package manager, and IDE integration for embedded systems (AVR, ESP32, STM32, RP2040, Teensy, etc.). Under the hood it combines:

1. **SCons** (a Python-based build engine, similar to Make/CMake) to compile `.cpp`/`.c` files and link them into `.elf` and `.hex`/`.bin` firmware images.
2. **Automatic Toolchain Management:** Downloads the exact compiler (`avr-g++` for Arduino UNO, `xtensa-esp32-elf-g++` for ESP32) and flasher (`avrdude`, `esptool`) into `~/.platformio/packages/`.
3. **Declarative Dependency Management (`lib_deps`):** Downloads version-pinned libraries into `firmware/.pio/libdeps/<env>/` so every developer builds with the exact same library versions.
4. **Multi-Environment Projects:** One codebase can target an **Arduino UNO** for bench tests today and an **ESP32-WROOM-32 / ESP32-S3-CAM** for micro-ROS tomorrow—all declared in a single `platformio.ini`.

---

## 2. Minimal PlatformIO Project ("Hello World")

Every PlatformIO project requires **only two files**:

```text
my_hello_world/
├── platformio.ini      # Build configuration (board, framework, libraries)
└── src/
    └── main.cpp        # Entrypoint containing setup() and loop()
```

### Minimal `platformio.ini`
```ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
monitor_speed = 115200
```

### Minimal `src/main.cpp`
```cpp
#include <Arduino.h>   // Required in .cpp files! (Arduino IDE hides this in .ino files)

void setup() {
    Serial.begin(115200);
    pinMode(LED_BUILTIN, OUTPUT);
    Serial.println(F("Hello from PlatformIO!"));
}

void loop() {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(500);
    digitalWrite(LED_BUILTIN, LOW);
    delay(500);
}
```

### Key Difference vs. Arduino `.ino` Sketches
* In Arduino IDE, `.ino` files are silently preprocessed to inject `#include <Arduino.h>` and forward-declare every function.
* In PlatformIO, you write **standard C++ (`.hpp` / `.cpp`)**:
  * You explicitly `#include <Arduino.h>` when using Arduino APIs (`Serial`, `millis()`, `constrain()`, `F()`).
  * Functions must be declared before they are called (or declared in `.hpp` headers inside `include/`).
  * PlatformIO automatically adds `include/` to the compiler's `-I` search path, so `#include "core/LegKinematics.hpp"` works from anywhere inside `src/`.

---

## 3. Line-by-Line Dissection of Our `firmware/platformio.ini`

Here is how our actual [`firmware/platformio.ini`](../platformio.ini) works:

```ini
[platformio]
default_envs = uno_servo_test
```
* **`[platformio]`** is the global project section.
* **`default_envs`** selects which `[env:...]` builds when you run `pio run` or click Build (`✓`) without explicitly picking an environment.

```ini
[env:uno_oled_test]
platform = atmelavr
board = uno
framework = arduino
monitor_speed = 115200
lib_deps =
    adafruit/Adafruit SSD1306@^2.5.13
    adafruit/Adafruit GFX Library@^1.11.11
build_src_filter =
    +<core/FaceRig.cpp>
    +<drivers/DisplayDriver.cpp>
    +<utils/I2cScanner.cpp>
    +<apps/oled_test_main.cpp>
```

| Directive | What It Does |
| :--- | :--- |
| **`platform = atmelavr`** | Tells PlatformIO to use the Atmel AVR 8-bit toolchain (`avr-gcc` / `avr-g++` + `avrdude`). On ESP32 later, this becomes `espressif32`. |
| **`board = uno`** | Sets MCU = `ATmega328P`, clock = `16 MHz`, Flash = `32 KB`, SRAM = `2 KB`, and bootloader upload protocol (`arduino` at `115200` baud). |
| **`framework = arduino`** | Links the Arduino core (`Arduino.h`, `Wire`, `Serial`, `millis()`). |
| **`monitor_speed = 115200`** | Configures `pio device monitor` to open the serial port at `115200` baud (must match `Serial.begin(HardwareCfg::kSerialBaud)`). |
| **`monitor_echo = no`** | *(In `uno_servo_test`)* Disables local terminal echo in PlatformIO's monitor so raw ANSI arrow keys (`ESC [ A` / `ESC [ B`) are not echoed back to move the cursor upward; instead, the UNO echoes printable typed characters cleanly. |
| **`lib_deps`** | Downloads pinned libraries from the PlatformIO Registry into `.pio/libdeps/<env>/`. The caret `^` (SemVer) allows compatible minor/patch updates (e.g., `^3.0.2` accepts `3.0.2 <= v < 4.0.0`) without breaking API changes. |
| **`build_src_filter`** | **Crucial multi-app mechanism!** By default, PlatformIO compiles *every* `.cpp` file under `src/`. Because we have *two* apps (`oled_test_main.cpp` and `servo_test_main.cpp`), both define `setup()` and `loop()`. Listing `+<file>` tells PlatformIO to compile **only** the files needed for that environment—preventing duplicate symbol linker errors and keeping Flash/SRAM usage tiny! |
| **`extra_scripts = pre:scripts/gen_servo_calibration.py`** | *(In `uno_servo_test`)* Hooks a Python script into PlatformIO's SCons build pipeline **before** C++ compilation starts (`pre:`). Every time you click Build or Upload, it reads `../config/servo_calibration.yaml`, validates your limits, and regenerates `include/config/ServoCalibration.hpp` automatically. |

---

## 4. What Lives Inside `firmware/.pio/` (and Why It's Gitignored)

When you build, PlatformIO creates `firmware/.pio/`:
* `.pio/libdeps/<env>/` — Downloaded third-party libraries (Adafruit SSD1306, GFX, BusIO, PWM Servo Driver).
* `.pio/build/<env>/` — Compiled `.o` object files, `firmware.elf` (debug binary), and `firmware.hex` (Intel HEX image flashed onto the UNO).

Because `.pio/` is 100% reproducible from `platformio.ini`, it is ignored in the root [`.gitignore`](../../.gitignore).

---

## 5. Embedded C++ Constraints on Arduino UNO (`ATmega328P`)

Writing clean C++ for an 8-bit Arduino UNO teaches habits that also make ESP32 firmware faster and safer:

1. **Only 2,048 bytes (2 KB) of SRAM:**
   * All global variables, stack frames, `Serial` buffers, and the `SSD1306` 1024-byte display framebuffer share that tiny 2 KB RAM.
   * **Solution used throughout our code:** Wrap every constant string in **`F("...")`** (e.g., `Serial.println(F("..."))`). On AVR, `F()` stores the text in **32 KB Flash (PROGMEM)** instead of copying it into 2 KB SRAM!
   * **No `Arduino String` heap allocation:** In `servo_test_main.cpp`, we use a fixed `char g_line[48]` buffer and C string functions (`strtok`, `strcmp`, `atoi`, `atof`) instead of `String` to eliminate heap fragmentation.
2. **C++11 Standard (`avr-g++` default):**
   * Arduino AVR compiles with `-std=gnu++11`. That's why our POD structs (`Vec3`, `JointAngles`, `LegMount`, `BodyTwist`) omit inline default member initializers so aggregate brace initialization (`LegMount{{x, y, z}, yaw}`) works cleanly in C++11.
3. **No Full C++ STL (`<vector>`, `<string>`):**
   * Embedded AVR uses fixed-size arrays (`kJointCal[4][3]`, `addrs[16]`) and `<stdint.h>` exact-width types (`uint8_t`, `int16_t`, `uint32_t`).

---

## 6. Essential PlatformIO CLI Commands

Even if you normally click buttons in VS Code, knowing the CLI commands is invaluable for automation and debugging:

```bash
cd firmware

# Build default environment (uno_servo_test)
pio run

# Build a specific environment
pio run -e uno_oled_test
pio run -e uno_servo_test

# Build & upload to Arduino UNO
pio run -e uno_servo_test -t upload

# Open Serial Monitor at the configured monitor_speed
pio device monitor -e uno_servo_test

# Upload + immediately open Serial Monitor
pio run -e uno_servo_test -t upload -t monitor

# Clean build artifacts
pio run -t clean
```

---

## 7. Where on the Web to Learn More

* **Official PlatformIO Documentation (Start Here):** https://docs.platformio.org/en/latest/
* **`platformio.ini` Complete Reference (every option explained):** https://docs.platformio.org/en/latest/projectconf/index.html
* **PlatformIO Library Registry (search & pin `lib_deps`):** https://registry.platformio.org/
* **PlatformIO Advanced Scripting (`extra_scripts` / SCons pre & post hooks):** https://docs.platformio.org/en/latest/scripting/index.html
* **PlatformIO CLI (`pio run`, `pio device monitor`, `pio test`):** https://docs.platformio.org/en/latest/core/userguide/index.html
* **Arduino AVR `PROGMEM` / `F()` Memory Guide:** https://docs.arduino.cc/language-reference/en/variables/utilities/PROGMEM/
* **PlatformIO + ESP32 Platform Docs (for Phase 1/2 migration):** https://docs.platformio.org/en/latest/platforms/espressif32.html
* **micro-ROS for PlatformIO (Phase 1/2 ROS 2 bridge):** https://github.com/micro-ROS/micro_ros_platformio
