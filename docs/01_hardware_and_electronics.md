# Hardware Specification, Electronics, and System Architecture

This document defines the mechanical parts, electronic Bill of Materials (BOM), mass budget, power distribution topology, I2C/PWM wiring, embedded FreeRTOS firmware architecture, and offboard ROS 2 pipeline for the 12-DoF Quadruped Spider Robot.

---

## 1. Mechanical Parts & Fasteners

* **3D-Printed Chassis (PLA, $\ge 3$–$4$ perimeters, 20% infill):** Based on the open-source [*regishsu* Spider Robot (SG90 original)](https://www.thingiverse.com/thing:1009659) (`body_u`, `body_d`, 4× `femur_1`, 2× `coxa_l`, 2× `coxa_r`, 2× `tibia_l`, 2× `tibia_r`, 8× `s_hold` rear pivot brackets).
  * *Coxa adaptation for MG90S at $J_{i,2}$:* The SG90 `coxa_l`/`coxa_r` cutout (`23.5 × 13.0 mm`) fits the MG90S body (`22.8 × 12.2 mm`); lightly sand by 0.2–0.4 mm if FDM shrinkage makes it tight, or use the [MG90-adapted *regishsu* files (`thing:2204279`)](https://www.thingiverse.com/thing:2204279).
* **Camera–IMU Sensor Mount (Phase 2 / VIO):** Rigid 3D-printed bracket co-locating the OV2640 camera and ICM-20948 IMU to maintain a fixed extrinsic transform for VIO/SLAM, with thin double-sided foam tape beneath the IMU to damp high-frequency servo vibration.
* **Fasteners (Verified via 3D STL Hole Analysis — SG90 Chassis):**
  The table below assumes servos do **not** include hardware and adds comfortable spares. See [`04_fasteners_and_stl_analysis.md`](./04_fasteners_and_stl_analysis.md) for part-by-part CAD measurements of both the SG90 and MG90 chassis, and [`guides/stl_hole_analysis_guide.md`](./guides/stl_hole_analysis_guide.md) to re-run the automated STL hole-detection script.

  | Fastener | Qty Required | **Recommended Buy (w/ Spares)** | Application & Stack-Up Notes |
  | :--- | :---: | :---: | :--- |
  | **M3 × 30 mm** machine screw | 6 | **10** | Body assembly (`body_u` + `body_d`, 6× Ø 2.99 mm holes, `24.6 mm` total height) |
  | **M3 nut** *(opt. M3 washer)* | 6 | **10** | Secures the 6× M3 body screws underneath `body_d` |
  | **M2 × 10 mm** machine screw | 24 | **35–40** | All **12 servo mounting ears** (`2.5 mm` ear + `4.5 mm` PLA = `7.0 mm`, leaving `3 mm` for nut) |
  | **M2 nut** | 24 | **35–40** | Locks the 24× M2 servo-ear screws (much more reliable than threading directly into PLA) |
  | **M1.6 × 8 mm** machine screw *(or **M1.7 × 6 mm** self-tapping)* | 16 | **25** | **8× `s_hold` rear pivots** (2 per leg × 2 holes; `4.2 mm` stack on `coxa`/`tibia_l`, `6.2 mm` on `tibia_r`) |
  | **M1.6 nut** *(if using M1.6 machine screws)* | 16 | **25** | Secures the `s_hold` pivots (not needed if using M1.7 self-tapping screws) |
  | **M2 × 4 mm** pan-head screw | 12 | **20** | **12 servo horn center shafts** (standard M2 thread on MG90S metal gears; fits SG90 nylon shafts; some MG90S clones use M2.5 × 4 mm) |

  > **Why both M2 and M1.6/M1.7?** In the original *regishsu* SG90 `.stl` files, `coxa_l`, `coxa_r`, and `tibia_l` have **Ø 1.99 mm** servo-ear holes (where M1.6 is too loose without nuts, so M2 + nut is ideal), whereas `body_u`, `tibia_r`, and the thin `1.2 mm` `s_hold` brackets have **Ø 1.59–1.60 mm** holes (which shrink to ~1.35–1.45 mm in FDM PLA, where forcing an M2 screw without pre-drilling can crack `s_hold`). Having both M2 and M1.6/M1.7 guarantees a clean, crack-free build. *(Note: the original SG90 `tibia_l.stl` and `tibia_r.stl` are slightly asymmetric in CAD—2.00 mm vs 1.60 mm servo holes and 3.0 mm vs 5.0 mm `s_hold` walls.)*

---

## 2. Electronic Components (BOM)

| Category | Component | Qty | Role and Key Specifications | Est. Price (BRL)* | Reference / Link |
| :--- | :--- | :---: | :--- | :---: | :--- |
| **Compute & Wi-Fi (Full / VIO)** | ESP32-S3-CAM N16R8 | 1 | Dual-core Xtensa LX7 (240 MHz), 16 MB Flash, 8 MB PSRAM, Wi-Fi 2.4 GHz, BLE 5.0; runs FreeRTOS + micro-ROS + camera *(usually sold bundled with OV2640/OV3660)* | 125–150 *(w/ cam)* | [Espressif SoC](https://www.espressif.com/en/products/socs/esp32-s3) · [Smart Kits (BR)](https://www.smartkits.com.br/placa-esp32-s3-cam-ov3660-3mp-wifi-bluetooth-5-0-ble-n16r8) · [Amazon](https://www.amazon.com/s?k=ESP32-S3-CAM+N16R8) |
| **Compute (Phase 1 Alt. — No Cam)** | ESP32-WROOM-32 DevKit V1 | 1 | Dual-core LX6 (240 MHz), 4 MB Flash, Wi-Fi + BLE, 3.3 V logic; runs full locomotion, OLED, IMU & micro-ROS locally while awaiting S3-CAM | 30–50 | [Espressif ESP32](https://www.espressif.com/en/products/socs/esp32) · [Mercado Livre (BR)](https://lista.mercadolivre.com.br/esp32-wroom-32-devkit) |
| **Camera (Full / VIO)** | OV2640 (2 MP, 160°) *or* OV3660 (3 MP) | 1 | 24-pin DVP with hardware JPEG compression (streamed at QVGA/VGA 20–30 FPS for VIO/SLAM) | *(included w/ S3-CAM, or 30–50 separate)* | [OV2640 160° Modules](https://www.amazon.com/s?k=OV2640+160+degree+24+pin+camera) |
| **IMU (Full / 9-DoF)** | InvenSense ICM-20948 | 1 | 9-DoF (3-axis Accel + Gyro + Mag), 3.3 V I2C (`0x68` / `0x69`), sampled at 100–200 Hz (lower noise for VIO/SLAM) | 70–130 | [TDK Datasheet](https://invensense.tdk.com/products/motion-tracking/9-axis/icm-20948/) · [Adafruit #4554](https://www.adafruit.com/product/4554) |
| **IMU (Phase 1 Alt. — 6-DoF)** | InvenSense MPU-6050 (`GY-521`) | 1 | 6-DoF (3-axis Accel + Gyro), 3.3 V I2C (`0x68`), 100–200 Hz; drop-in low-cost option for ROS 2 `/imu/data_raw` & body stabilization | 12–22 | [TDK MPU-6050](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6050/) · [Mercado Livre (BR)](https://lista.mercadolivre.com.br/mpu-6050-gy-521) |
| **Display (Eyes/Status)** | OLED 0.96" 128×64 I2C (`SSD1306`, White/Blue) | 1 | 4-pin 3.3 V I2C (`0x3C`); animated robot eyes during walking + IP/Wi-Fi/battery status on boot | 22–38 | [SSD1306 0.96" I2C](https://www.amazon.com/s?k=0.96+inch+OLED+128x64+I2C+SSD1306+white) |
| **PWM Servo Driver** | PCA9685 (16-Channel, 12-Bit I2C PWM) | 1 | Offloads 50 Hz PWM generation for all 12 servos over 400 kHz I2C (`0x40`); `VCC` = 3.3 V logic, `V+` = 5 V/6 V servos | 33–55 | [NXP Datasheet](https://www.nxp.com/products/power-management/lighting-driver-and-controller-ics/led-controllers/16-channel-12-bit-pwm-fm-plus-ic-bus-led-controller:PCA9685) · [Adafruit #815](https://www.adafruit.com/product/815) |
| **Actuators ($J_1, J_3$)** | Micro Servo SG90 (9 g, 180°, nylon gear) | 8 | Coxa yaw ($J_{i,1}$) and Tibia pitch ($J_{i,3}$); $\tau_{\text{stall}} \approx 1.6\text{ kgf}\cdot\text{cm}$ ($0.157\text{ N}\cdot\text{m}$) at 5 V | 80–115 *(~10–14 ea in kits)* | [TowerPro SG90](https://towerpro.com.tw/product/sg90-analog/) |
| **Actuators ($J_2$)** | Micro Servo MG90S (13.4 g, 180°, metal gear) | 4 | Femur pitch ($J_{i,2}$), primary load-bearing joint; $\tau_{\text{stall}} \approx 2.2\text{ kgf}\cdot\text{cm}$ ($0.216\text{ N}\cdot\text{m}$) at 6 V | 70–120 *(~17–30 ea)* | [TowerPro MG90S](https://towerpro.com.tw/product/mg90s/) |
| **Battery (Option A1 — Primary)** | 2× 18650 Cells (2200–3000 mAh, e.g., ICR 2200 mAh / Samsung 25R / LG HG2) + 2S Holder | 1 | 7.4 V nominal / 8.4 V max; real capacity (avoid fake "9800 mAh" cells); flat/button top, wired to P4 male plug (center-positive) | 55–125 *(2× 20–50 + holder 15–25)* | [2× 18650 Holders](https://www.amazon.com/s?k=2x+18650+battery+holder+2S) |
| **Battery (Option A2 — Future Alt.)** | 2S LiPo 1000 mAh (25C–35C) *(lighter)* | 1 | 7.4 V nominal / 8.4 V max; lighter alternative for maximum Trot torque margin (requires 2S balance charger) | 80–160 | [2S 1000 mAh LiPo](https://www.amazon.com/s?k=2S+LiPo+1000mAh+7.4V+XT30) |
| **Bench Supply (Option B)** | External 12 V DC (2 A–5 A, P4 male, center-positive) | 1 | Tethered testing/calibration; even a `12 V 2 A` (`24 W`) supply delivers ~4 A at `5 V` via the XL4015 buck | 25–45 *(12 V 5 A)* | [9 V 5 A DC Adapters](https://www.amazon.com/s?k=9V+5A+DC+power+supply+5.5x2.1mm) |
| **Shared Power Connector** | P4 (`5.5×2.1 mm`) 5 A Screw-Terminal Pair (1× Female + 1× Male) | 1 pair | Single shared power input (center-positive): Female on chassis (also Star Ground node), Male on 2× 18650 holder. *Avoid 1 A `DC-005` breadboard jacks!* *(Alt.: XT30/XT60)* | 6–15 | [Conector P4 c/ Borne (BR)](https://lista.mercadolivre.com.br/conector-p4-macho-femea-com-borne) |
| **Power & Logic Wiring** | Flexible 100% Copper Wire (`0.50–0.75 mm²` / `20–18 AWG` power + DuPont `10 cm` logic) | 1 set | `0.50–0.75 mm²` (red/black) for P4 → XL4015 → PCA9685 `V+` & Star Ground; `10 cm` DuPont jumpers for I2C, `3.3 V`, `OE`, and ADC | 20–40 | [Silicone Wire & Jumpers (BR)](https://lista.mercadolivre.com.br/fio-silicone-18awg-20awg) |
| **Servo Power Bus** | XL4015 5 A Buck Regulator (DC-DC Step-Down, 5 V / 6 V) | 1 | Dedicated high-current 5 A rail (multi-turn pot + heatsink) feeding the PCA9685 servo power terminal (`V+`) *(alt.: 5 A UBEC)* | 12–22 | [XL4015 Datasheet](https://www.xlsemi.com/datasheet/XL4015%20datasheet.pdf) · [Mercado Livre (BR)](https://lista.mercadolivre.com.br/xl4015-5a) |
| **Logic Power Bus** | Mini-360 *or* MP1584EN Buck Regulator (5 V, 1.8 A cont. / 3 A peak) | 1 | Isolated 5.0 V rail powering the ESP32 (`5V` pin), preventing servo brownouts *(lock trimpot w/ hot glue after setting 5.00 V)* | 10–20 | [Mini-360 Guide](https://components101.com/modules/mini360-1.8a-dc-dc-adjustable-buck-converter-module) · [MP1584EN Datasheet](https://www.monolithicpower.com/en/mp1584.html) |

> **Standard Lab Passives & Tools (Not Listed Above):** Decoupling capacitors (**1× 1000 µF 16 V** on PCA9685 `V+`, **1× 220–470 µF 16 V** on the Mini-360/MP1584EN `5 V` output, and **100 nF (`104`)** ceramic bypass/filter caps), resistors (**10 kΩ + 3.3 kΩ 1%** for the 12 V-safe battery ADC divider and **10 kΩ** pull-up for `OE`), main ≥ 5 A SPST switch, solder, multimeter, 18650 charger, and servo tester are documented separately in [`05_lab_equipment.md`](./05_lab_equipment.md).

*\*Estimated Brazil retail averages (Mercado Livre, RoboCore, MakerHero, Smart Kits), excluding shipping, 3D-printed PLA filament, fasteners, and lab passives/tools.*
* **Phase 1 Build — Fast Brazil Setup (ESP32-WROOM-32 + MPU-6050, no camera, w/ 2× 18650 + P4 + wiring):** **BRL 375 – 670** *(subtract ~BRL 25–45 if reusing an existing 12 V 2 A+ P4 supply)*
* **Full VIO/SLAM Build (ESP32-S3-CAM + ICM-20948, w/ Option A1: 2× 18650 + P4 + wiring):** **BRL 525 – 875**
* **Full VIO/SLAM Build (ESP32-S3-CAM + ICM-20948, w/ Option A2: 2S LiPo + wiring):** **BRL 550 – 910**

---

## 3. Hybrid Actuator Strategy & Estimated Mass Budget ($M$)

Rather than using 12 identical SG90 servos (which stall at $J_{i,2}$ during Trot) or 12 heavier MG90S servos (which increase distal leg inertia and cost), this design uses a **hybrid configuration**: lightweight **SG90** servos at $J_{i,1}$ and $J_{i,3}$, and higher-torque metal-gear **MG90S** servos powered at **6 V** at the four femur pitch joints ($J_{i,2}$). See [`02_kinematics_and_gait.md`](./02_kinematics_and_gait.md) for the full static equilibrium and torque derivation.

| Subsystem / Component | Mass (g) |
| :--- | :---: |
| Actuators: 8× SG90 (~10 g ea) + 4× MG90S (~14.5 g ea w/ wire) | 138 |
| 3D-Printed PLA Chassis (*regishsu*, ~20% infill) | 130 |
| PCA9685 PWM Driver Board | 10 |
| ESP32-S3-CAM N16R8 + OV2640 160° Camera *(or ESP32-WROOM-32)* | 18 |
| IMU Breakout (`ICM-20948` or `MPU-6050`) | 4 |
| OLED 0.96" 128×64 I2C Display (`SSD1306`) | 5 |
| Voltage Regulators (XL4015 5 A + Mini-360 / MP1584EN) | 25 |
| Decoupling Capacitors, P4 Connector, Wiring & Fasteners | 30 |
| **Subtotal (Mechanics + Electronics)** | **360 g** |
| **Total — Lightweight (w/ 2S LiPo 1000 mAh, ~55 g)** | **415 g ($0.415\text{ kg}$)** |
| **Total — 18650 Holder (w/ 2× 18650 + holder, ~115 g)** | **475 g ($0.475\text{ kg}$)** |

*(For baseline comparison in torque analysis, an all-SG90 build with a 2S LiPo has a total mass of $M \approx 400\text{ g} = 0.400\text{ kg}$.)*

---

## 4. Power Distribution Topology & Electrical Schematic

The complete power distribution, single shared power input connector, 3.3 V I2C bus, and 12-channel servo wiring are illustrated in the electrical schematic:
* **LaTeX Source:** [`diagrams/electrical_connection_diagrams.tex`](./diagrams/electrical_connection_diagrams.tex)
* **Compiled PDF:** [`diagrams/electrical_connection_diagrams.pdf`](./diagrams/electrical_connection_diagrams.pdf) *(generated via `cmake -B build && cmake --build build`; see [`guides/latex_build_guide.md`](./guides/latex_build_guide.md))*

```text
[2x 18650 Battery Holder (7.4-8.4V)] --(P4 Male)--+
                   OR (connect ONE at a time)     +==> [Shared P4 Female Input (5 A)]
[External 12V DC Supply (2-5A)] -------(P4 Male)--+       |
                                                          +---> [XL4015 5V/6V 5A] ---> [1000uF Cap] ---> PCA9685 V+ (12 Servos)
                                                          |
                                                          +---> [Mini-360 / MP1584EN 5V] ---> [220-470uF Cap] ---> ESP32 (5V pin)
                                                          |                                      └──> ESP32 3.3V out ---> PCA9685 VCC, IMU VDD, OLED VCC
                                                          |
                                                          +---> [10k / 3.3k Divider + 100nF] ---> ESP32 ADC Pin (12V-Safe Voltage Sense)
```

### Single Shared Power Input (2× 18650 Holder *or* External 12 V Supply)
To keep the power circuitry simple, efficient, and foolproof—with **no diodes and zero voltage drop**—the robot uses **one single chassis power input connector** (`P4 5.5×2.1 mm` 5 A screw-terminal female, center-positive):
* **Untethered Mode (Battery):** Wire the **2× 18650 battery holder** to a center-positive P4 male plug (`7.4 V` nominal / `8.4 V` fully charged).
* **Tethered Bench Mode (12 V Adapter):** Unplug the battery holder and plug an **external 12 V DC supply (2 A–5 A)** directly into that same P4 female input. *(Even a `12 V 2 A` = `24 W` adapter delivers ~`4 A` at `5 V` through the XL4015 buck!)*
* **Why This Is Safe:** Both sources mate to the **same physical connector**, making it physically impossible to connect both at once and eliminating battery back-feeding risk.

### Critical Electrical Design Rules
* **Separate `V+` and `VCC` on the PCA9685:** The high-current servo rail from the XL4015 (5 V or 6 V) connects *only* to the PCA9685 `V+` terminal block. The PCA9685 logic supply (`VCC`), IMU (`VDD`), and SSD1306 OLED (`VCC`) **must be powered from 3.3 V** (from the ESP32 3.3 V regulator) so that the shared I2C `SDA`/`SCL` pull-up resistors stay at 3.3 V. Powering `PCA9685 VCC` from 5 V would pull the I2C bus to 5 V and risk damaging the 3.3 V-only ESP32 and IMU.
* **Star Grounding:** All grounds (`GND`)—battery/supply input `(-)`, XL4015 `IN-`, and Mini-360/MP1584EN `IN-`—must meet at **one single physical node** right at the P4 input `(-)` terminal so 4 A servo return spikes never flow through the ESP32's ground wire.
* **Servo Voltage Note:** When running the XL4015 at **6 V** to maximize MG90S torque, note that SG90 servos are nominally rated for 4.8 V–6.0 V; verify that the specific SG90 batch does not overheat at 6.0 V during sustained bench tests, or dial the XL4015 to 5.0 V for Crawl-only missions. *(Due to the XL4015's ~1.2 V dropout, a 6.0 V setting will smoothly track `V_bat - 1.2 V` once a 2S battery dips below ~7.2 V, while 5.0 V stays regulated down to the 6.6 V cutoff.)*

---

## 5. I2C Bus and PCA9685 Channel Allocation

* **Shared I2C Bus (400 kHz Fast Mode):** Connects ESP32 `SDA`/`SCL` (`GPIO 21`/`22` on ESP32-WROOM-32; configurable on ESP32-S3) to:
  * **PCA9685:** Default address `0x40` (all 12 channels updated in $< 1.5\text{ ms}$ via auto-increment register writes).
  * **IMU (`ICM-20948` or `MPU-6050`):** Default address `0x68` (or `0x69` if `AD0` is pulled high).
  * **OLED 0.96" (`SSD1306`):** Default address `0x3C` (refreshed at ~10–15 Hz on Core 0 via a FreeRTOS I2C mutex for animated eyes and boot IP/battery status, without delaying the 50 Hz servo/IMU loop).
* **PCA9685 Channel Map (4×4 Bank Layout — 1 Bank of 4 per Leg):**
  * Leg 1 (FL): Ch `0` ($J_{1,1}$), Ch `1` ($J_{1,2}$), Ch `2` ($J_{1,3}$) *(Ch `3` unused)*
  * Leg 2 (RL): Ch `4` ($J_{2,1}$), Ch `5` ($J_{2,2}$), Ch `6` ($J_{2,3}$) *(Ch `7` unused)*
  * Leg 3 (FR): Ch `8` ($J_{3,1}$), Ch `9` ($J_{3,2}$), Ch `10` ($J_{3,3}$) *(Ch `11` unused)*
  * Leg 4 (RR): Ch `12` ($J_{4,1}$), Ch `13` ($J_{4,2}$), Ch `14` ($J_{4,3}$) *(Ch `15` unused)*
* **Hardware Safety Cutoff (`OE`):** Connect the PCA9685 active-low Output Enable (`OE`) pin to an ESP32 GPIO (with an external 10 kΩ pull-up resistor so servos remain disabled during boot/reset until firmware explicitly enables them).

---

## 6. Dual-Core Embedded Firmware & Offboard ROS 2 Architecture

### 6.1 Dual-Core ESP32 FreeRTOS Split
To prevent high-bandwidth camera/networking traffic from introducing jitter into the real-time gait and IK loop, FreeRTOS tasks are pinned to separate 240 MHz cores:
* **Core 0 — Networking, OLED, and Vision Pipeline:**
  * 2.4 GHz Wi-Fi 802.11n stack + SSD1306 OLED status/eyes (10–15 Hz).
  * *(Phase 2 — ESP32-S3-CAM):* OV2640 DVP DMA capture into 8 MB PSRAM with hardware JPEG compression (`VGA 640×480` or `QVGA 320×240`, `jpeg_quality = 10–12`, locked short exposure) streamed over raw UDP with monotonic microsecond timestamps ($\approx 3\text{--}5\text{ Mbps}$ at 25 FPS).
* **Core 1 — Real-Time Control and Telemetry (micro-ROS):**
  * **micro-ROS (XRCE-DDS over UDP):**
    * *Subscribes:* `/joint_commands` (`sensor_msgs/JointState` or `Float32MultiArray`) and `/cmd_vel` (`geometry_msgs/Twist`).
    * *Publishes:* `/imu/data_raw` (`sensor_msgs/Imu` at 100–200 Hz), `/imu/mag` (`sensor_msgs/MagneticField`, on ICM-20948), and `/battery_state` (`sensor_msgs/BatteryState` at 1 Hz).
  * **Deterministic 50 Hz Control Loop:** Polls IMU, advances gait phase $\Phi(t)$, evaluates analytic IK, and writes all 12 PCA9685 channels over 400 kHz I2C.
  * **Battery Monitoring and Undervoltage Protection:** Samples the input/2S battery voltage via the 12 V-safe `10 kΩ / 3.3 kΩ` divider (plus `100 nF` RC filter cap):

$$
V_{\text{ADC}} = V_{\text{IN}} \cdot \frac{3.3}{10 + 3.3} \approx 0.2481\,V_{\text{IN}} \quad \Rightarrow \quad 2.08\text{ V at } 8.4\text{ V (2S full)},\;\; 2.98\text{ V at } 12.0\text{ V (bench)}
$$

    If $V_{\text{bat}} < 6.6\text{ V}$ (3.3 V/cell under load), firmware drives the PCA9685 `OE` pin HIGH to immediately disable all 12 servos and protect the cells from over-discharge.

### 6.2 Offboard PC ROS 2 Pipeline
* **micro-ROS Agent:** Bridges XRCE-DDS UDP packets from ESP32 Core 1 into the standard ROS 2 DDS graph (compatible with **ROS 2 Jazzy** and **ROS 2 Kilted** on Ubuntu 24.04).
* **Teleoperation:** Pairs an **8BitDo Bluetooth controller** directly to the offboard PC (avoiding 2.4 GHz Wi-Fi/BLE radio contention on the ESP32), running `joy_node` + `teleop_twist_joy` to publish `/cmd_vel`.
* **VIO / SLAM *(Phase 2)*:** Camera UDP bridge node republishes JPEG frames as `sensor_msgs/CompressedImage` + `sensor_msgs/CameraInfo` for **OpenVINS** or **ORB-SLAM3** (optionally paired with a lightweight YOLO dynamic-object mask).

### 6.3 Network State Machine and Operating Modes
Because the ESP32 shares a single 2.4 GHz radio between Wi-Fi and BLE, both radios are **never active simultaneously**:

```text
[Power On]
    │
    ▼
[1. WiFiMulti Auto-Connect (15 s timeout)] ──(Known SSID found)──► [MODE A: ROS 2 / VIO (Default)]
    │                                                               • Wi-Fi ON, BLE OFF
    │ (No known network in 15 s)                                    • mDNS: spider.local
    ▼                                                               • micro-ROS UDP + Camera UDP
[MODE B: Standalone BLE Fallback]
    • Wi-Fi OFF, BLE ON
    • Accepts direct Android App commands (vx, vy, wz, gait)
    • Optional: App can push new Wi-Fi SSID/password over BLE ──► Save to NVS & Reboot

[Trigger Anytime: Hold onboard BOOT (GPIO 0) button for 3 s]
    ▼
[MODE C: Wi-Fi Setup Captive Portal (3 min timeout)]
    • Broadcasts temporary AP "SpiderRobot-Setup"
    • Phone/PC browser selects new lab/home Wi-Fi + ROS 2 Agent IP ──► Save to NVS & Reboot
```

### 6.4 Firmware Development & Flashing Toolchain (Ubuntu 24.04 + PlatformIO)
* **IDE & Build System:** **VS Code + PlatformIO** (`espressif32` platform, `arduino` framework on FreeRTOS).
* **Example `platformio.ini` (Phase 1 `esp32dev` + Phase 2 `esp32-s3-cam`):**
  ```ini
  [env:esp32dev]
  platform = espressif32
  board = esp32dev
  framework = arduino
  board_build.partitions = huge_app.csv
  board_microros_distro = kilted        ; or 'jazzy' — must match PC micro-ROS Agent
  board_microros_transport = wifi
  lib_deps =
      https://github.com/micro-ROS/micro_ros_platformio
      adafruit/Adafruit PWM Servo Driver Library
      adafruit/Adafruit MPU6050
      adafruit/Adafruit SSD1306
      adafruit/Adafruit GFX Library
      tzapu/WiFiManager

  [env:esp32-s3-cam]
  platform = espressif32
  board = esp32-s3-devkitc-1
  framework = arduino
  board_build.arduino.memory_type = qio_opi
  board_microros_distro = kilted
  board_microros_transport = wifi
  lib_deps =
      https://github.com/micro-ROS/micro_ros_platformio
      adafruit/Adafruit PWM Servo Driver Library
      sparkfun/SparkFun 9DoF IMU Breakout - ICM 20948
      adafruit/Adafruit SSD1306
      adafruit/Adafruit GFX Library
      tzapu/WiFiManager
  ```
* **Ubuntu 24.04 Host Prerequisites:**
  * Grant serial-port access once: `sudo usermod -aG dialout $USER` (re-login required). If `/dev/ttyUSB0` disconnects immediately, remove Ubuntu's Braille daemon: `sudo apt remove brltty`.
  * Launch the matching offboard micro-ROS Agent over UDP:
    ```bash
    docker run -it --rm --net=host microros/micro-ros-agent:kilted udp4 --port 8888
    ```
