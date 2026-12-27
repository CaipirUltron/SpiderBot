# 12-DoF Quadruped Spider Robot

An open-source, low-cost **12-degree-of-freedom (12-DoF) quadruped spider robot** based on the *regishsu* 3D-printed chassis, designed for omnidirectional teleoperated locomotion (**Crawl** & **Trot** gaits) via **ESP32 / micro-ROS / ROS 2** and offboard **Visual-Inertial Odometry (VIO) / SLAM**.

![12-DoF Quadruped Spider Robot Mechanical Assembly](./docs/images/assembly.jpeg)

---

## 1. Platform Overview

* **Mechanics:** Four radially symmetric 3-DoF legs ($J_{i,1}$ Coxa Yaw, $J_{i,2}$ Femur Pitch, $J_{i,3}$ Tibia Pitch) using a hybrid actuator setup (**8× SG90** at $J_1, J_3$ + **4× MG90S** metal-gear servos at load-bearing $J_2$).
* **Power Architecture:** Single shared **P4 (`5.5×2.1 mm`, 5 A)** power input (2× 18650 lithium cells *or* 12 V bench supply — physically preventing dual connection), feeding an **XL4015 (5 A)** servo rail (`5 V / 6 V`) and an isolated **Mini-360 / MP1584EN (`5.0 V`)** logic rail with Star Grounding and firmware undervoltage cutoff (`< 6.6 V`).
* **Split Compute Architecture:**
  * **Onboard (ESP32 — Phase 1 `ESP32-WROOM-32` + `MPU-6050`; Phase 2 `ESP32-S3-CAM N16R8` + `ICM-20948` + `OV2640`):** FreeRTOS dual-core firmware running 50 Hz analytic IK + gait control via a **PCA9685** I2C PWM driver, **SSD1306 OLED** eyes/status, micro-ROS over Wi-Fi, and BLE fallback.
  * **Offboard PC (ROS 2 Jazzy / Kilted):** Runs the micro-ROS Agent, Bluetooth gamepad teleoperation (`/cmd_vel`), and *(Phase 2)* monocular-inertial VIO/SLAM (OpenVINS / ORB-SLAM3).

---

## 2. Documentation Index

| Document | Contents |
| :--- | :--- |
| **[01 — Hardware, Electronics & Architecture](./docs/01_hardware_and_electronics.md)** | Full BOM (Phase 1 fast build & Phase 2 VIO/SLAM) with BRL estimates, mass budget, power topology, I2C/PCA9685 map, FreeRTOS/ROS 2 architecture, and `platformio.ini` reference. |
| **[02 — Kinematics, Gaits & Torque Analysis](./docs/02_kinematics_and_gait.md)** | Coordinate frames, DH parameters, Forward/Differential/Analytic Inverse Kinematics, PWM mapping, Crawl & Trot trajectory equations, and static torque validation. |
| **[03 — Bench Bring-Up & Calibration](./docs/03_bringup_and_calibration.md)** | Step-by-step assembly & power-up runbook: multimeter rail checks, CCPM servo centering, I2C scan, neutral-pose offsets, undervoltage cutoff test, and Kalibr VIO calibration. |
| **[04 — Fasteners BOM & STL Hole Analysis](./docs/04_fasteners_and_stl_analysis.md)** | Automated 3D CAD hole measurements for both **SG90** and **MG90** chassis, including exact screw shopping list and the SG90 `tibia_l` vs `tibia_r` CAD asymmetry. |
| **[05 — Lab Equipment & Bench Consumables](./docs/05_lab_equipment.md)** | Multimeter, servo tester, 18650 charger, soldering tools, wire gauges, connectors, and standard passive/protection kits. |
| **[06 — Mechanical Structure (v2 Custom Chassis)](./docs/06_mechanical_structure.md)** | Parametric `build123d` v2 leg design (integrated pivot pegs, widened U-channels, M2 standardization, neutral-pose alignment) and part inventory. |
| **[Guide — Building LaTeX Diagrams](./docs/guides/latex_build_guide.md)** | How to compile and clean the vector kinematic and electrical schematics via CMake. |
| **[Guide — STL Hole-Detection Script](./docs/guides/stl_hole_analysis_guide.md)** | How to run [`scripts/analyze_stl_holes.py`](./scripts/analyze_stl_holes.py) and generate annotated orthographic plots. |
| **[Guide — STL Mesh Repair (`admesh`)](./docs/guides/stl_repair_guide.md)** | How to batch-repair SketchUp `.stl` meshes into `cad/*/repaired/` with [`scripts/repair_models.sh`](./scripts/repair_models.sh). |

### Vector Diagrams (LaTeX → PDF)
* **Electrical Schematic:** [`docs/diagrams/electrical_connection_diagrams.tex`](./docs/diagrams/electrical_connection_diagrams.tex) → compiles to [`docs/diagrams/electrical_connection_diagrams.pdf`](./docs/diagrams/electrical_connection_diagrams.pdf)
* **Kinematic Diagrams:** [`docs/diagrams/kinematic_diagrams_body_4_legs_and_single_leg.tex`](./docs/diagrams/kinematic_diagrams_body_4_legs_and_single_leg.tex) → compiles to [`docs/diagrams/kinematic_diagrams_body_4_legs_and_single_leg.pdf`](./docs/diagrams/kinematic_diagrams_body_4_legs_and_single_leg.pdf)

---

## 3. Repository Layout

```text
spider-quadruped/
├── README.md                 # Project overview & documentation index
├── CMakeLists.txt            # Compiles docs/diagrams/*.tex -> docs/diagrams/*.pdf (artifacts in build/)
├── cad/                      # Original 3D-printed chassis STLs (sg90/ and mg90/)
├── docs/                     # Engineering specs, bring-up guides, LaTeX diagrams & images
├── scripts/                  # CAD utilities (analyze_stl_holes.py, repair_models.sh)
├── firmware/                 # Embedded ESP32 PlatformIO firmware (upcoming)
└── ros_ws/                   # Offboard ROS 2 teleop & VIO/SLAM workspace (upcoming)
```

---

## 4. Quick-Start Commands

### Build & Clean LaTeX Diagrams
```bash
# Compile PDFs into docs/diagrams/ (keeps .aux/.log inside build/)
cmake -B build && cmake --build build

# Clean build artifacts in build/, docs/diagrams/, and root
make -C build clean
make -C build clean-all
```

### Run Automated STL Hole Inspection & Mesh Repair
```bash
# Repair SketchUp STLs (outputs to cad/*/repaired/)
./scripts/repair_models.sh cad/sg90/files
./scripts/repair_models.sh cad/mg90/files

# Detect cylindrical screw holes & generate verification plots
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/mg90 cad/mg90/files/*.stl
```
