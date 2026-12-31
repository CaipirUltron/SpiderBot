# Spider Quadruped Firmware — PlatformIO & Embedded C++ Course

Welcome to the complete technical handbook and self-paced course for the **12-DoF Quadruped Spider Robot** firmware (`firmware/`).

These documents explain **every file, class, algorithm, dependency library, and PlatformIO mechanism** developed so far—from a minimal "Hello World" PlatformIO setup up to analytic Inverse Kinematics, velocity-driven Crawl/Trot gait generation, and a 4-eye parametric OLED face rig.

---

## Course Syllabus

| Lesson | Document | What You Will Learn |
| :---: | :--- | :--- |
| **1** | [01_platformio_fundamentals.md](./01_platformio_fundamentals.md) | What PlatformIO is, minimal "Hello World" project, line-by-line breakdown of `platformio.ini`, multi-environment builds (`build_src_filter`), SCons pre-build hooks, AVR constraints (2 KB SRAM, `F()`, C++11), and official web resources |
| **2** | [02_config_and_i2c_utilities.md](./02_config_and_i2c_utilities.md) | `HardwareCfg.hpp`, the Single-Source-of-Truth YAML → C++ code-generation pipeline (`servo_calibration.yaml` → `gen_servo_calibration.py` → `ServoCalibration.hpp`), piecewise-linear calibration math, and the shared `I2cScanner` utility |
| **3** | [03_hardware_drivers_and_libraries.md](./03_hardware_drivers_and_libraries.md) | Dependency injection (`TwoWire&`), `DisplayDriver` + `Adafruit_SSD1306` + `Adafruit_GFX` (1 KB framebuffer, eyelid triangle masks), and `ServoDriver` + `Adafruit_PWMServoDriver` (PCA9685 12-bit PWM, 50 Hz prescaler, `FULL_OFF` bit) |
| **4** | [04_core_algorithms_rig_kinematics_gait.md](./04_core_algorithms_rig_kinematics_gait.md) | Hardware-free `core/` architecture: `FaceRig` (fixed-point integer easing & unit-disk clamping), `LegKinematics` (FLU frames, FK, analytic elbow-up IK, workspace projection), and `GaitEngine` (Crawl + CM sway, Trot, cycloid swing, no-slip stance) |
| **5** | [05_interactive_apps_and_cli.md](./05_interactive_apps_and_cli.md) | Non-blocking `millis()` superloops, `oled_test_main.cpp` (single-key Rig Studio), `servo_test_main.cpp` (ANSI `↑`/`↓` escape decoder, zero-heap Serial parser, `CliMode` state machine, `\r\033[K` console hygiene) |

---

## Layered Architecture Overview

The firmware follows a strict **4-layer separation of concerns** so pure math and state machines can run identically on an 8-bit **Arduino UNO**, a 32-bit **ESP32 (FreeRTOS + micro-ROS)**, or a **Linux desktop (`g++`)** for unit testing:

```text
┌─────────────────────────────────────────────────────────────────────────┐
│  Layer 4: Applications (firmware/src/apps/)                             │
│    • oled_test_main.cpp    (UNO OLED Bring-Up & Rig Studio CLI)         │
│    • servo_test_main.cpp   (UNO PCA9685 Calibration, IK & Gait CLI)     │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ orchestrates
        ┌───────────────────────┴───────────────────────┐
        ▼                                               ▼
┌─────────────────────────────────────┐ ┌─────────────────────────────────┐
│  Layer 3: Core Logic (core/)        │ │  Layer 2: Drivers (drivers/)    │
│  (100% hardware-free C++)           │ │  (Thin hardware adapters)       │
│    • FaceRig       (4-eye engine)   │ │    • DisplayDriver (SSD1306)    │
│    • LegKinematics (FK & elbow IK)  │ │    • ServoDriver   (PCA9685)    │
│    • GaitEngine    (Crawl & Trot)   │ │                                 │
└─────────────────────────────────────┘ └────────────────┬────────────────┘
                                                         │ uses Wire & utils
┌────────────────────────────────────────────────────────┴────────────────┐
│  Layer 1: Config & Shared Utilities (config/, utils/, scripts/)         │
│    • HardwareCfg.hpp       (baud, 400 kHz I2C, addresses, 4x4 bank map) │
│    • ServoCalibration.hpp  (auto-generated from servo_calibration.yaml) │
│    • I2cScanner            (stateless 7-bit I2C bus discovery)          │
└─────────────────────────────────────────────────────────────────────────┘
```

For quick bench wiring tables and Serial Monitor cheat sheets, see [`firmware/README.md`](../README.md).
