# 12-DoF Quadruped Spider Robot: System Architecture, Kinematic Modeling, and Gait Analysis

This document is the complete engineering specification for an open-source, 12-degree-of-freedom (12-DoF) quadruped spider robot based on the *regishsu* 3D-printed chassis. It covers the project scope, hardware bill of materials (BOM), coordinate conventions, forward/differential/inverse kinematics, gait generation, static torque and actuator sizing, and the embedded ESP32-S3 / ROS 2 computational architecture.

![12-DoF Quadruped Spider Robot Mechanical Assembly](./assembly.jpeg)

---

## 1. Project Overview and Design Objectives

### 1.1 Platform Summary
The robot is a compact, low-cost, **12-DoF quadruped spider** featuring four radially symmetric legs ($i \in \{1, 2, 3, 4\}$: Front-Left, Front-Right, Rear-Left, Rear-Right). Each leg has **3 actuated revolute joints**:
1. **Coxa Yaw ($J_{i,1}$):** Vertical-axis hip rotation that sweeps the leg forward and backward in the horizontal plane.
2. **Femur Pitch ($J_{i,2}$):** Horizontal-axis shoulder rotation that lifts and lowers the leg; this is the primary load-bearing joint.
3. **Tibia Pitch ($J_{i,3}$):** Horizontal-axis knee rotation (parallel to $J_{i,2}$) that extends and retracts the foot tip.

The mechanical frame is derived from the open-source *regishsu* spider robot chassis, modified to accept higher-torque metal-gear servos at the load-bearing femur joints ($J_{i,2}$) and a rigid sensor bracket for onboard vision and inertial sensing.

### 1.2 Design Objectives
* **Teleoperated Omnidirectional Locomotion:** Accept standard velocity commands (linear $v_x, v_y$ and yaw rate $\omega_z$) and translate them into coordinated 12-joint trajectories supporting both **Crawl** (statically stable) and **Trot** (faster, dynamically alternating) gaits.
* **Offboard Visual-Inertial Odometry (VIO) / SLAM:** Stream synchronized wide-angle monocular imagery and high-rate 9-DoF inertial measurements over Wi-Fi to an offboard PC running ROS 2 and a VIO/SLAM pipeline (OpenVINS or ORB-SLAM3).
* **Deterministic Low-Cost Control:** Decouple high-bandwidth video streaming from real-time servo actuation and IMU polling on a single dual-core microcontroller without introducing control-loop jitter.
* **Simple, Foolproof Dual-Option Power:** Support both untethered 2S lithium battery operation (via a 2× 18650 battery holder or 2S LiPo pack) and tethered 9 V–12 V bench-supply testing through a **single shared power input connector**—physically preventing both sources from ever being connected simultaneously—with isolated logic/actuator rails and firmware-enforced battery undervoltage protection.

### 1.3 High-Level System Architecture
To keep onboard mass and cost low, computation is split between the **robot** and an **offboard PC** over 2.4 GHz Wi-Fi:
* **Onboard (ESP32-S3-CAM):** Runs a FreeRTOS firmware split across two cores. **Core 0** captures JPEG-compressed frames from the OV2640 camera and streams them over raw UDP. **Core 1** runs a **micro-ROS** client, polls the ICM-20948 IMU, executes the 50 Hz gait and inverse kinematics (IK) loop, and drives all 12 servos via a **PCA9685** I2C PWM controller.
* **Offboard PC (ROS 2):** Runs the **micro-ROS Agent**, a UDP camera bridge node, the VIO/SLAM estimator, and a Bluetooth gamepad teleoperation stack that publishes velocity commands to the standard ROS 2 `/cmd_vel` (`geometry_msgs/Twist`) topic.

---

## 2. Hardware Specification, Bill of Materials (BOM), and Mass Budget

All hardware components referenced in the kinematic, torque, and software sections are defined below.

### 2.1 Mechanical Parts
* **3D-Printed Chassis (PLA, $\ge 3$–$4$ perimeters, 20% infill):** Based on the open-source [*regishsu* Spider Robot (SG90 original)](https://www.thingiverse.com/thing:1009659) (`body_u`, `body_d`, 4× `femur`, 4× `tibia`, 8× `s_hold`/`hinge` rear pivot brackets).
  * *Coxa adaptation:* Use the [MG90-adapted *regishsu* chassis/coxa files (`thing:2204279`)](https://www.thingiverse.com/thing:2204279) or sand the standard SG90 coxa pocket by 0.4–0.6 mm to accommodate the slightly taller MG90S servo body at $J_{i,2}$.
* **Camera–IMU Sensor Mount:** Rigid 3D-printed bracket co-locating the OV2640 camera and ICM-20948 IMU to maintain a fixed extrinsic transform for VIO/SLAM, with thin double-sided foam tape beneath the IMU to damp high-frequency servo vibration.
* **Fasteners (Verified via 3D STL Hole Analysis — SG90 Chassis):**
  The table below assumes servos do **not** include hardware and adds comfortable spares. See [`docs/fasteners_bom_and_stl_analysis.md`](./docs/fasteners_bom_and_stl_analysis.md) for part-by-part CAD measurements of both the SG90 and MG90 chassis, and [`docs/stl_hole_analysis_guide.md`](./docs/stl_hole_analysis_guide.md) to re-run the automated STL hole-detection script.

  | Fastener | Qty Required | **Recommended Buy (w/ Spares)** | Application & Stack-Up Notes |
  | :--- | :---: | :---: | :--- |
  | **M3 × 30 mm** machine screw | 6 | **10** | Body assembly (`body_u` + `body_d`, 6× Ø 2.99 mm holes, `24.6 mm` total height) |
  | **M3 nut** *(opt. M3 washer)* | 6 | **10** | Secures the 6× M3 body screws underneath `body_d` |
  | **M2 × 10 mm** machine screw | 24 | **35–40** | All **12 servo mounting ears** (`2.5 mm` ear + `4.5 mm` PLA = `7.0 mm`, leaving `3 mm` for nut) |
  | **M2 nut** | 24 | **35–40** | Locks the 24× M2 servo-ear screws (much more reliable than threading directly into PLA) |
  | **M1.6 × 8 mm** machine screw *(or **M1.7 × 6 mm** self-tapping)* | 16 | **25** | **8× `s_hold` rear pivots** (2 per leg × 2 holes; `4.2 mm` stack on `coxa`/`tibia_l`, `6.2 mm` on `tibia_r`) |
  | **M1.6 nut** *(if using M1.6 machine screws)* | 16 | **25** | Secures the `s_hold` pivots (not needed if using M1.7 self-tapping screws) |
  | **M2 × 4 mm** pan-head screw | 12 | **20** | **12 servo horn center shafts** (standard M2 thread on MG90S metal gears; fits SG90 nylon shafts) |

  > **Why both M2 and M1.6/M1.7?** In the original *regishsu* SG90 `.stl` files, `coxa_l`, `coxa_r`, and `tibia_l` have **Ø 1.99 mm** servo-ear holes (where M1.6 is too loose without nuts, so M2 + nut is ideal), whereas `body_u`, `tibia_r`, and the thin `1.2 mm` `s_hold` brackets have **Ø 1.59–1.60 mm** holes (which shrink to ~1.35–1.45 mm in FDM PLA, where forcing an M2 screw without pre-drilling can crack `s_hold`). Having both M2 and M1.6/M1.7 guarantees a clean, crack-free build. *(Note: the original SG90 `tibia_l.stl` and `tibia_r.stl` are slightly asymmetric in CAD—2.00 mm vs 1.60 mm servo holes and 3.0 mm vs 5.0 mm `s_hold` walls.)*

### 2.2 Electronic Components

| Category | Component | Qty | Role and Key Specifications | Reference / Link |
| :--- | :--- | :---: | :--- | :--- |
| **Compute & Wi-Fi** | ESP32-S3-CAM N16R8 | 1 | Dual-core Xtensa LX7 (240 MHz), 16 MB Flash, 8 MB PSRAM, Wi-Fi 2.4 GHz, BLE 5.0; runs FreeRTOS + micro-ROS | [Espressif SoC](https://www.espressif.com/en/products/socs/esp32-s3) · [Smart Kits (BR)](https://www.smartkits.com.br/placa-esp32-s3-cam-ov3660-3mp-wifi-bluetooth-5-0-ble-n16r8) · [Amazon](https://www.amazon.com/s?k=ESP32-S3-CAM+N16R8) |
| **Camera** | OV2640 (2 MP, 160°) *or* OV3660 (3 MP) | 1 | 24-pin DVP with hardware JPEG compression (streamed at QVGA/VGA 20–30 FPS for VIO/SLAM) | [OV2640 160° Modules](https://www.amazon.com/s?k=OV2640+160+degree+24+pin+camera) |
| **IMU** | InvenSense ICM-20948 | 1 | 9-DoF (3-axis Accel + Gyro + Mag), 3.3 V I2C (`0x68` / `0x69`), sampled at 100–200 Hz | [TDK Datasheet](https://invensense.tdk.com/products/motion-tracking/9-axis/icm-20948/) · [Adafruit #4554](https://www.adafruit.com/product/4554) |
| **Display (Eyes/Status)** | OLED 0.96" 128×64 I2C (`SSD1306`, White/Blue) | 1 | 4-pin 3.3 V I2C (`0x3C`); animated robot eyes during walking + IP/Wi-Fi/battery status on boot | [SSD1306 0.96" I2C](https://www.amazon.com/s?k=0.96+inch+OLED+128x64+I2C+SSD1306+white) |
| **PWM Servo Driver** | PCA9685 (16-Channel, 12-Bit I2C PWM) | 1 | Offloads 50 Hz PWM generation for all 12 servos over 400 kHz I2C (`0x40`); `VCC` = 3.3 V logic, `V+` = 5 V/6 V servos | [NXP Datasheet](https://www.nxp.com/products/power-management/lighting-driver-and-controller-ics/led-controllers/16-channel-12-bit-pwm-fm-plus-ic-bus-led-controller:PCA9685) · [Adafruit #815](https://www.adafruit.com/product/815) |
| **Actuators ($J_1, J_3$)** | Micro Servo SG90 (9 g, 180°, nylon gear) | 8 | Coxa yaw ($J_{i,1}$) and Tibia pitch ($J_{i,3}$); $\tau_{\text{stall}} \approx 1.6\text{ kgf}\cdot\text{cm}$ ($0.157\text{ N}\cdot\text{m}$) at 5 V | [TowerPro SG90](https://towerpro.com.tw/product/sg90-analog/) |
| **Actuators ($J_2$)** | Micro Servo MG90S (13.4 g, 180°, metal gear) | 4 | Femur pitch ($J_{i,2}$), primary load-bearing joint; $\tau_{\text{stall}} \approx 2.2\text{ kgf}\cdot\text{cm}$ ($0.216\text{ N}\cdot\text{m}$) at 6 V | [TowerPro MG90S](https://towerpro.com.tw/product/mg90s/) |
| **Battery (Option A1)** | 2× 18650 Lithium-Ion Cells + 2S Holder | 1 | 7.4 V nominal / 8.4 V max; wired with matching plug for the shared power input | [2× 18650 Holders](https://www.amazon.com/s?k=2x+18650+battery+holder+2S) |
| **Battery (Option A2)** | 2S LiPo 1000 mAh (25C–35C) *(lighter)* | 1 | 7.4 V nominal / 8.4 V max; lighter alternative for maximum Trot torque margin | [2S 1000 mAh LiPo](https://www.amazon.com/s?k=2S+LiPo+1000mAh+7.4V+XT30) |
| **Bench Supply (Option B)** | External 9 V–12 V DC (3 A–5 A) | 1 | Tethered testing/calibration; uses the same plug as the battery holder | [9 V 5 A DC Adapters](https://www.amazon.com/s?k=9V+5A+DC+power+supply+5.5x2.1mm) |
| **Shared Power Connector** | XT30 Pair *or* 5.5×2.1 mm DC Jack + Plugs | 1 set | Single chassis power input shared by the battery holder and the 9 V supply (physically ensures only one source connects at a time) | [XT30 Connectors](https://www.amazon.com/s?k=XT30+male+female+connector+set) · [DC 5.5×2.1 mm](https://www.amazon.com/s?k=5.5x2.1mm+DC+power+jack+plug) |
| **Servo Power Bus** | UBEC 5 V / 6 V, 5 A (e.g., Hobbywing 5A V2) | 1 | Dedicated high-current rail feeding the PCA9685 servo power terminal (`V+`) | [Hobbywing 5A UBEC](https://www.hobbywing.com/en/products/ubec5a.html) |
| **Logic Power Bus** | Buck Regulator 5 V, 2 A–3 A (e.g., Mini-360) | 1 | Isolated 5 V rail powering the ESP32-S3 (`5V` pin), preventing servo brownouts | [Mini-360 Guide](https://components101.com/modules/mini360-1.8a-dc-dc-adjustable-buck-converter-module) · [Search Modules](https://www.amazon.com/s?k=Mini-360+buck+converter+module) |
| **Decoupling** | Electrolytic Capacitor 1000 µF (10 V–16 V) | 1 | Mounted across PCA9685 `V+` / `GND` to absorb transient servo inrush currents | [1000 µF 16 V Caps](https://www.amazon.com/s?k=1000uF+16V+electrolytic+capacitor) |
| **Battery Telemetry** | Resistors (10 kΩ + 4.7 kΩ, 1%) | 2 | Resistive voltage divider scaling $V_{\text{bat}}$ into the ESP32-S3 ADC input range | [1% Metal Film Kit](https://www.amazon.com/s?k=10k+4.7k+1%25+metal+film+resistor+kit) |

### 2.3 Hybrid Actuator Strategy (8× SG90 + 4× MG90S)
Rather than using 12 identical SG90 servos (which stall at $J_{i,2}$ during Trot) or 12 heavier MG90S servos (which increase distal leg inertia and cost), this design uses a **hybrid configuration**: lightweight **SG90** servos at $J_{i,1}$ and $J_{i,3}$, and higher-torque metal-gear **MG90S** servos powered at **6 V** at the four femur pitch joints ($J_{i,2}$). The full static equilibrium and torque derivation validating this choice is presented in **Section 6**.

### 2.4 Estimated Mass Breakdown ($M$)

| Subsystem / Component | Mass (g) |
| :--- | :---: |
| Actuators: 8× SG90 (~10 g ea) + 4× MG90S (~14.5 g ea w/ wire) | 138 |
| 3D-Printed PLA Chassis (*regishsu*, ~20% infill) | 130 |
| PCA9685 PWM Driver Board | 10 |
| ESP32-S3-CAM N16R8 + OV2640 160° Camera | 18 |
| ICM-20948 9-DoF IMU Breakout | 4 |
| OLED 0.96" 128×64 I2C Display (`SSD1306`) | 5 |
| Voltage Regulators (UBEC 5 A + Mini-360) | 25 |
| 1000 µF Capacitor, Shared Power Connector, Wiring & Fasteners | 30 |
| **Subtotal (Mechanics + Electronics)** | **360 g** |
| **Total — Lightweight (w/ 2S LiPo 1000 mAh, ~55 g)** | **415 g ($0.415\text{ kg}$)** |
| **Total — 18650 Holder (w/ 2× 18650 + holder, ~115 g)** | **475 g ($0.475\text{ kg}$)** |

*(For baseline comparison in Section 6.2, an all-SG90 build with a 2S LiPo has a total mass of $M \approx 400\text{ g} = 0.400\text{ kg}$.)*

---

## 3. Coordinate Frames, Geometric Conventions, and Kinematic Diagrams

To maintain strict mathematical consistency across all four legs ($i \in \{1, 2, 3, 4\}$ corresponding to Front-Left, Front-Right, Rear-Left, and Rear-Right), the following frames and conventions are established:

* **Body Frame ($\mathcal{F}_B$):** Origin located at the robot's **Center of Mass (CM)**. The $x_B$-axis points forward, $y_B$ points left, and $z_B$ points vertically upward ($z_B = x_B \times y_B$).
* **Leg Mounting Offset Vectors ($o_i$):** Because the exact position of the CM depends on final battery and payload placement, the origin of the $i$-th leg's shoulder joint ($J_{i,1}$) is parameterized in $\mathcal{F}_B$ by a constant offset vector:

$$
o_i = \begin{bmatrix} o_{i,x} \\ o_{i,y} \\ o_{i,z} \end{bmatrix} \in \mathbb{R}^3
$$

along with a fixed mounting yaw angle $\psi_i$ about $z_B$.

* **Leg Local Shoulder Frame ($\mathcal{F}_{0,i}$):** Origin at $J_{i,1}$, rotated by $\psi_i$ around $z_B$ relative to $\mathcal{F}_B$, such that $z_{0,i} \parallel z_B$ and $x_{0,i}$ points radially outward along the neutral coxa direction.
* **Identical Mechanical Link Lengths:** All four legs share the same constant link dimensions:
  * $L_1$: Coxa length (between $J_{i,1}$ and $J_{i,2}$), strictly perpendicular to the vertical rotation axis $z_{0,i}$ ($d_1 = 0$). Nominal value: $L_1 = 0.028\text{ m}$ ($28\text{ mm}$).
  * $L_2$: Femur length (between $J_{i,2}$ and $J_{i,3}$). Nominal value: $L_2 = 0.055\text{ m}$ ($55\text{ mm}$).
  * $L_3$: Tibia length (between $J_{i,3}$ and the foot tip). Nominal value: $L_3 = 0.078\text{ m}$ ($78\text{ mm}$).
* **Joint Angles ($q_i$):** For leg $i$, the joint configuration vector is $q_i = [q_{i,1},\; q_{i,2},\; q_{i,3}]^T \in \mathbb{R}^3$:
  * $q_{i,1}$ (Coxa Yaw): Rotation about $z_{0,i}$.
  * $q_{i,2}$ (Femur Pitch) and $q_{i,3}$ (Tibia Pitch): Rotations about parallel horizontal axes orthogonal to the vertical leg plane.
  * **Zero Configuration ($q_{i,2} = 0,\; q_{i,3} = 0$):** All three links ($L_1, L_2, L_3$) are collinear and fully extended horizontally along the radial direction.
  * **Right-Hand Rule:** Viewed laterally with the pitch axes pointing out of the page ($\odot$), counter-clockwise (CCW) rotation is positive ($+$) and clockwise (CW) rotation is negative ($-$). In the standard spider (*elbow-up*) stance, $q_{i,2} > 0$ and $q_{i,3} < 0$.

### 3.1 Leg Mounting Parameters in Body Frame ($\mathcal{F}_B$)

Assuming a symmetric X-shaped *regishsu* chassis with nominal shoulder half-spacing $a_x \approx 0.035\text{ m}$, $a_y \approx 0.035\text{ m}$, and CM offset $\Delta p_{\text{CM}} = [c_x,\; c_y,\; c_z]^T$ relative to the geometric center of the chassis:

| Leg Index ($i$) | Leg Name | Mounting Offset $o_i = [o_{i,x},\; o_{i,y},\; o_{i,z}]^T$ | Mounting Yaw ($\psi_i$) |
| :---: | :--- | :--- | :---: |
| $1$ | Front-Left (FL) | $[+a_x - c_x,\; +a_y - c_y,\; -c_z]^T$ | $+\frac{\pi}{4}$ ($+45^\circ$) |
| $2$ | Front-Right (FR) | $[+a_x - c_x,\; -a_y - c_y,\; -c_z]^T$ | $-\frac{\pi}{4}$ ($-45^\circ$) |
| $3$ | Rear-Left (RL) | $[-a_x - c_x,\; +a_y - c_y,\; -c_z]^T$ | $+\frac{3\pi}{4}$ ($+135^\circ$) |
| $4$ | Rear-Right (RR) | $[-a_x - c_x,\; -a_y - c_y,\; -c_z]^T$ | $-\frac{3\pi}{4}$ ($-135^\circ$) |

### 3.2 Denavit–Hartenberg (DH) Parameters of the $i$-th Leg

Using standard DH conventions from the local shoulder frame $\mathcal{F}_{0,i}$ ($J_{i,1}$) to the foot tip ($p_i^{(0)}$):

| Link $j$ | Joint | $\theta_j$ | $d_j$ | $a_j$ | $\alpha_j$ |
| :---: | :--- | :---: | :---: | :---: | :---: |
| $1$ | $J_{i,1}$ (Coxa — Yaw) | $q_{i,1}$ | $0$ | $L_1$ | $+\frac{\pi}{2}$ ($+90^\circ$) |
| $2$ | $J_{i,2}$ (Femur — Pitch) | $q_{i,2}$ | $0$ | $L_2$ | $0$ |
| $3$ | $J_{i,3}$ (Tibia — Pitch) | $q_{i,3}$ | $0$ | $L_3$ | $0$ |

### 3.3 Kinematic Diagrams

The vector kinematic diagrams (generated from [`kinematic_diagrams_body_4_legs_and_single_leg.tex`](./kinematic_diagrams_body_4_legs_and_single_leg.tex)) illustrate:
1. **Body + 4 Legs (Top View in $\mathcal{F}_B$):** CM origin, offset vectors $o_1, \dots, o_4$, mounting yaw angles $\psi_i$, and horizontal pitch axes of $J_{i,2}$ and $J_{i,3}$.
2. **Single $i$-th Leg (Side View $r_i\text{--}z$ and Top View $x_{0,i}\text{--}y_{0,i}$):** Orthogonality $z_{0,i} \perp L_1$, radial projections $r_i$ and $d_i$, and right-hand-rule sign conventions ($q_{i,2} > 0$, $q_{i,3} < 0$).

> **Building the LaTeX Diagrams:** Compiled PDFs are not tracked in Git. Build both the kinematic and electrical diagrams using CMake (intermediate artifacts stay in `build/`, final PDFs are placed in the project root — see [`docs/latex_build_guide.md`](./docs/latex_build_guide.md)):
> ```bash
> cmake -B build && cmake --build build
> ```
> To clean all LaTeX compilation artifacts (both inside `build/` and any stray TeXstudio files in the project root):
> ```bash
> cmake --build build --target clean      # or: make -C build clean
> cmake --build build --target clean-all  # removes any stray LaTeX junk in root + build/
> ```

---

## 4. Leg Kinematics (Forward, Differential, and Inverse)

### 4.1 Direct (Forward) Kinematics of the $i$-th Leg

#### Local Shoulder Frame ($\mathcal{F}_{0,i}$)
Given the joint vector $q_i = [q_{i,1},\; q_{i,2},\; q_{i,3}]^T$, let $r_i$ denote the horizontal radial distance from the $z_{0,i}$ axis to the foot tip in $\mathcal{F}_{0,i}$:

$$
r_i(q_{i,2}, q_{i,3}) = L_1 + L_2 \cos(q_{i,2}) + L_3 \cos(q_{i,2} + q_{i,3})
$$

The position of the $i$-th foot tip $p_i^{(0)} = [x_i^{(0)},\; y_i^{(0)},\; z_i^{(0)}]^T$ in $\mathcal{F}_{0,i}$ is:

$$
p_i^{(0)}(q_i) = \begin{bmatrix} r_i \cos(q_{i,1}) \\ r_i \sin(q_{i,1}) \\ L_2 \sin(q_{i,2}) + L_3 \sin(q_{i,2} + q_{i,3}) \end{bmatrix}
$$

#### Body Frame ($\mathcal{F}_B$, Origin at CM)
Transforming $p_i^{(0)}$ into the body frame $\mathcal{F}_B$ using the planar rotation matrix $R_z(\psi_i)$ and the CM-to-shoulder offset vector $o_i$:

$$
p_i(q_i) \equiv p_i^{(B)}(q_i) = o_i + R_z(\psi_i)\,p_i^{(0)}(q_i)
$$

where:

$$
R_z(\psi_i) = \begin{bmatrix} \cos\psi_i & -\sin\psi_i & 0 \\ \sin\psi_i & \cos\psi_i & 0 \\ 0 & 0 & 1 \end{bmatrix}
$$

### 4.2 Differential Kinematics and Singularities

Differentiating $p_i^{(0)}(q_i)$ with respect to time yields the local foot velocity $\dot{p}_i^{(0)} = J_i^{(0)}(q_i)\,\dot{q}_i$, where the $3 \times 3$ local geometric Jacobian $J_i^{(0)}(q_i) = \frac{\partial p_i^{(0)}}{\partial q_i}$ is:

$$
J_i^{(0)}(q_i) = \begin{bmatrix} -r_i s_1 & (-L_2 s_2 - L_3 s_{23}) c_1 & -L_3 s_{23} c_1 \\ r_i c_1 & (-L_2 s_2 - L_3 s_{23}) s_1 & -L_3 s_{23} s_1 \\ 0 & L_2 c_2 + L_3 c_{23} & L_3 c_{23} \end{bmatrix}
$$

using the shorthand $c_1 = \cos(q_{i,1})$, $s_1 = \sin(q_{i,1})$, $c_2 = \cos(q_{i,2})$, $s_2 = \sin(q_{i,2})$, $c_{23} = \cos(q_{i,2} + q_{i,3})$, and $s_{23} = \sin(q_{i,2} + q_{i,3})$.

Because $o_i$ and $\psi_i$ are constant for a rigid chassis, the foot tip velocity $\dot{p}_i \equiv \dot{p}_i^{(B)}$ in the body frame $\mathcal{F}_B$ is:

$$
\dot{p}_i = J_i(q_i)\,\dot{q}_i, \qquad J_i(q_i) = R_z(\psi_i)\,J_i^{(0)}(q_i)
$$

The determinant of the Jacobian is:

$$
\det J_i(q_i) = \det J_i^{(0)}(q_i) = -r_i L_2 L_3 \sin(q_{i,3})
$$

Away from kinematic singularities ($r_i \neq 0$ and $q_{i,3} \notin \{0, \pm\pi\}$, i.e., the leg is neither collapsed onto the $z_{0,i}$ axis nor fully straightened/folded), the required joint angular velocities for a desired foot velocity $\dot{p}_i$ are:

$$
\dot{q}_i = J_i^{-1}(q_i)\,\dot{p}_i = \left(J_i^{(0)}(q_i)\right)^{-1} R_z(-\psi_i)\,\dot{p}_i
$$

### 4.3 Analytic Inverse Kinematics (IK) of the $i$-th Leg

Given a desired foot tip target $p_i = [p_{i,x},\; p_{i,y},\; p_{i,z}]^T$ expressed in the body frame $\mathcal{F}_B$:

1. **Transform Target to Local Shoulder Frame ($\mathcal{F}_{0,i}$):**

$$
p_i^{(0)} = \begin{bmatrix} x_i^{(0)} \\ y_i^{(0)} \\ z_i^{(0)} \end{bmatrix} = R_z(-\psi_i)\left(p_i - o_i\right)
$$

2. **Coxa Yaw Angle ($q_{i,1}$):**
   Operating in the outward radial half-plane ($r_i > 0$):

$$
q_{i,1} = \operatorname{atan2}\!\left(y_i^{(0)},\; x_i^{(0)}\right)
$$

3. **Reduction to Planar 2-DoF Problem:**
   Projecting into the vertical leg plane ($r_i\text{--}z$):

$$
r_i = \sqrt{\left(x_i^{(0)}\right)^2 + \left(y_i^{(0)}\right)^2}, \qquad d_i = r_i - L_1, \qquad D_i^2 = d_i^2 + \left(z_i^{(0)}\right)^2
$$

   **Workspace Reachability Condition:**

$$
|L_2 - L_3| \le \sqrt{D_i^2} \le L_2 + L_3
$$

   For the nominal link lengths ($L_2 = 0.055\text{ m}$, $L_3 = 0.078\text{ m}$), this corresponds to $0.023\text{ m} \le \sqrt{D_i^2} \le 0.133\text{ m}$.
   *(In firmware, if $\sqrt{D_i^2} > L_2 + L_3 - \epsilon$ or $\sqrt{D_i^2} < |L_2 - L_3| + \epsilon$, the planar vector $[d_i,\; z_i^{(0)}]^T$ is scaled proportionally to the nearest valid boundary to prevent `NaN` errors and singularities.)*

4. **Tibia Pitch Angle ($q_{i,3}$, *elbow-up* branch $q_{i,3} \in [-\pi, 0]$):**

$$
c_{i,3} = \operatorname{clamp}\!\left(\frac{D_i^2 - L_2^2 - L_3^2}{2 L_2 L_3},\; -1,\; 1\right)
$$

$$
q_{i,3} = \operatorname{atan2}\!\left(-\sqrt{1 - c_{i,3}^2},\; c_{i,3}\right)
$$

5. **Femur Pitch Angle ($q_{i,2}$):**

$$
q_{i,2} = \operatorname{atan2}\!\left(z_i^{(0)},\; d_i\right) - \operatorname{atan2}\!\left(L_3 \sin(q_{i,3}),\; L_2 + L_3 \cos(q_{i,3})\right)
$$

6. **Physical Servo Angle and PCA9685 PWM Mapping:**
   To account for mirrored left/right servo mounting orientations and mechanical horn zero-offsets, each kinematic angle $q_{i,j}$ (in radians) is mapped to a physical servo angle $\theta_{i,j} \in [0, \pi]$ (i.e., $0^\circ\text{--}180^\circ$):

$$
\theta_{i,j} = \operatorname{clamp}\!\left(\theta_{0,i,j} + s_{i,j}\,q_{i,j},\; \theta_{\min,i,j},\; \theta_{\max,i,j}\right), \qquad s_{i,j} \in \{-1, +1\}
$$

   where $\theta_{0,i,j}$ is the calibrated servo angle corresponding to $q_{i,j} = 0$, $s_{i,j}$ is the mounting direction sign, and $[\theta_{\min,i,j},\; \theta_{\max,i,j}]$ enforces software joint limits to avoid mechanical self-collision.

   The **PCA9685** (introduced in Section 2.2) generates 50 Hz ($T_{\text{PWM}} = 20\text{ ms}$) servo pulses with 12-bit resolution ($4096$ counts per period, $\approx 4.88\text{ }\mu\text{s/count}$). For a servo calibrated to pulse range $[t_{\min},\; t_{\max}]$ (typically $500\text{--}2500\text{ }\mu\text{s}$ across $0\text{--}\pi\text{ rad}$), the 12-bit PWM count written to the PCA9685 channel is:

$$
t_{\text{pulse}}(\theta_{i,j}) = t_{\min} + \frac{\theta_{i,j}}{\pi}\left(t_{\max} - t_{\min}\right), \qquad \text{ticks}_{i,j} = \operatorname{round}\!\left(\frac{t_{\text{pulse}}(\theta_{i,j})}{20000\text{ }\mu\text{s}} \times 4096\right)
$$

---

## 5. Gait Modeling and Velocity-Driven Trajectory Generation

### 5.1 Gait Phase Formulation
A periodic gait is defined by its cycle period $T$, duty factor $\beta \in (0,1)$ (fraction of the cycle each foot spends in ground contact), and per-leg phase offsets $\phi_i \in [0, 1)$ for $i \in \{1,2,3,4\}$ (FL, FR, RL, RR). At normalized global phase $\Phi(t) = (t / T) \bmod 1$, the local phase of leg $i$ is $\varphi_i = (\Phi + \phi_i) \bmod 1$:

* **Stance Phase** ($\varphi_i \in [0, \beta)$): Foot is in contact with the ground, supporting and propelling the body. Normalized stance progress is $u_{\text{st}} = \varphi_i / \beta \in [0, 1)$.
* **Swing Phase** ($\varphi_i \in [\beta, 1)$): Foot is lifted and advanced to the next foothold. Normalized swing progress is $u_{\text{sw}} = (\varphi_i - \beta) / (1 - \beta) \in [0, 1)$.

### 5.2 Crawl vs. Trot Gait Patterns

| Gait | Duty Factor ($\beta$) | Legs in Stance | Phase Offsets $[\phi_1, \phi_2, \phi_3, \phi_4]$ (FL, FR, RL, RR) | Stability Type |
| :--- | :---: | :--- | :---: | :--- |
| **Crawl** | $0.75$ | 3 legs (1 swings at a time; sequence: RR → FR → RL → FL) | $[0.00,\; 0.50,\; 0.25,\; 0.75]$ | Statically stable (CM stays inside support triangle) |
| **Trot** | $0.50$ | 2 diagonal legs (FL+RR / FR+RL) | $[0.00,\; 0.50,\; 0.50,\; 0.00]$ | Dynamically stable (rapid diagonal alternation) |

### 5.3 Velocity-Driven Trajectory Generation (Twist $\to$ Foot Motion)

Let $p_{i,\text{nom}} \in \mathbb{R}^3$ denote the **nominal neutral foothold** of leg $i$ in $\mathcal{F}_B$ when standing at rest. Given a commanded body twist $v_B = [v_x,\; v_y,\; 0]^T$ and yaw rate $\omega_B = [0,\; 0,\; \omega_z]^T$ received from ROS 2 (`/cmd_vel`):

* **Stance Phase (No-Slip Condition):**
  For a foot planted on the ground without slipping, its velocity relative to the body frame $\mathcal{F}_B$ must oppose the rigid-body motion at point $p_i$:

$$
\dot{p}_{i,\text{st}} = -\left(v_B + \omega_B \times p_i\right) = \begin{bmatrix} -v_x + \omega_z p_{i,y} \\ -v_y - \omega_z p_{i,x} \\ 0 \end{bmatrix}
$$

  The corresponding joint velocities can be computed via differential kinematics: $\dot{q}_i = J_i^{-1}(q_i)\,\dot{p}_{i,\text{st}}$. Over the stance duration $T_{\text{st}} = \beta T$, the horizontal stride vector evaluated at $p_{i,\text{nom}}$ is $\Delta p_i = -T_{\text{st}} \dot{p}_{i,\text{st}}$, yielding the linear stance foot trajectory:

$$
p_{i,\text{st}}(u_{\text{st}}) = p_{i,\text{nom}} + \left(\frac{1}{2} - u_{\text{st}}\right)\Delta p_i
$$

  which sweeps smoothly from the forward touchdown point ($p_{i,\text{nom}} + \frac{1}{2}\Delta p_i$ at $u_{\text{st}}=0$) to the rear liftoff point ($p_{i,\text{nom}} - \frac{1}{2}\Delta p_i$ at $u_{\text{st}}=1$).

* **Swing Phase (Cycloid Horizontal + Sinusoidal Vertical Clearance):**
  To advance the foot from $-\frac{1}{2}\Delta p_i$ back to $+\frac{1}{2}\Delta p_i$ with step clearance height $h$ and **zero horizontal slip velocity** at liftoff ($u_{\text{sw}} = 0$) and touchdown ($u_{\text{sw}} = 1$):

$$
p_{i,\text{sw}}(u_{\text{sw}}) = p_{i,\text{nom}} + \left(-\frac{1}{2} + u_{\text{sw}} - \frac{\sin(2\pi u_{\text{sw}})}{2\pi}\right)\Delta p_i + \begin{bmatrix} 0 \\ 0 \\ h \sin(\pi u_{\text{sw}}) \end{bmatrix}
$$

  *(Note: If zero vertical touchdown velocity is also desired to further soften footstep impacts for VIO/SLAM, replace $h \sin(\pi u_{\text{sw}})$ with $h \sin^2(\pi u_{\text{sw}}) = \frac{h}{2}(1 - \cos(2\pi u_{\text{sw}}))$.)*

* **Swing-to-Stance Speed Ratio:**
  Because $T_{\text{sw}} = \frac{1-\beta}{\beta} T_{\text{st}}$, the swing foot must traverse $\Delta p_i$ at $\frac{\beta}{1-\beta}$ times the stance speed: **$3\times$ faster than body speed in Crawl** ($\beta = 0.75$) versus **$1\times$ in Trot** ($\beta = 0.50$). This is why servo angular speed becomes the primary velocity bottleneck in Crawl.

---

## 6. Static Equilibrium, Joint Torque Analysis, and Actuator Validation

### 6.1 Body–Leg Coupling and Principle of Virtual Work

Let $\mathcal{C} \subseteq \{1,2,3,4\}$ be the set of $k = |\mathcal{C}|$ legs currently in stance, with ground reaction forces $f_i \in \mathbb{R}^3$ (exerted by the ground on foot $i$, expressed in $\mathcal{F}_B$, subject to unilateral contact $f_{i,z} \ge 0$). Neglecting leg inertia during quasi-static motion, force and moment equilibrium about the CM (origin of $\mathcal{F}_B$) requires:

$$
\underbrace{\begin{bmatrix} I_3 & \cdots & I_3 \\ [p_{i_1}]_\times & \cdots & [p_{i_k}]_\times \end{bmatrix}}_{A(\mathcal{C}) \in \mathbb{R}^{6 \times 3k}} \begin{bmatrix} f_{i_1} \\ \vdots \\ f_{i_k} \end{bmatrix} = \begin{bmatrix} -M g \\ 0 \end{bmatrix}, \qquad g = \begin{bmatrix} 0 \\ 0 \\ -9.81 \end{bmatrix}\text{ m/s}^2
$$

where $[p_i]_\times$ is the $3\times 3$ skew-symmetric cross-product matrix of $p_i$ and $M$ is the total robot mass from Section 2.4.

By the principle of virtual work ($\tau_i^T \delta q_i + f_i^T \delta p_i = 0$), the static joint torque vector $\tau_i = [\tau_{i,1},\; \tau_{i,2},\; \tau_{i,3}]^T$ required to sustain ground reaction force $f_i$ is:

$$
\tau_i = -J_i^T(q_i)\,f_i = -\left(J_i^{(0)}(q_i)\right)^T R_z(-\psi_i)\,f_i
$$

For a vertical ground reaction $f_{i,z}$ and horizontal propulsion/friction force $f_{i,t} = \mu f_{i,z}$ (evaluated at neutral coxa $q_{i,1} = 0$), the joint torque magnitudes simplify to:

$$
|\tau_{i,1}| = r_i |f_{i,t}|, \qquad |\tau_{i,2}| = d_i f_{i,z}, \qquad |\tau_{i,3}| = \left|L_3 \cos(q_{i,2} + q_{i,3})\right| f_{i,z}
$$

### 6.2 Numerical Torque and Gait Speed Evaluation

Evaluating the peak load-bearing torque at $J_{i,2}$ under 2S LiPo power ($M = 0.400\text{ kg}$ for 12× SG90; $M = 0.418\text{ kg}$ for the hybrid 8× SG90 + 4× MG90S build), with:
* Compact nominal stance: $d = 45\text{ mm}$, $z = -65\text{ mm}$, stride $S = 50\text{ mm}$, step clearance $h = 20\text{ mm}$.
* Peak effective lever arm including stride extension and dynamic touchdown/friction margin (producing $\approx 1.61\text{ kgf}\cdot\text{cm}$ in 2-leg Trot at $M=0.400\text{ kg}$ and $\approx 1.68\text{ kgf}\cdot\text{cm}$ at $M=0.418\text{ kg}$, with Crawl at $\frac{2}{3}$ of Trot when CM is shifted into the 3-leg support triangle).
* Rated stall torques: $\tau_{\text{stall, SG90}} = 1.6\text{ kgf}\cdot\text{cm}$ (5 V) and $\tau_{\text{stall, MG90S}} = 2.2\text{ kgf}\cdot\text{cm}$ (6 V).

| Actuator Setup & Servo Rail Voltage | Gait | Peak $|\tau_{i,2}| / \tau_{\text{stall}}$ | Theoretical $v_{x,\max}$ | Realistic VIO Cruise Speed | Dominant Bottleneck |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **12× SG90 (5 V)** | Crawl ($\beta=0.75$) | 67.1% | 9.7 cm/s | 6–8 cm/s | $J_2$ swing speed |
| **12× SG90 (5 V)** | Trot ($\beta=0.50$) | **100.7% (Stall)** | 0.0 cm/s | Not viable | $J_2$ stalls at touchdown |
| **8× SG90 + 4× MG90S (6 V)** | Crawl ($\beta=0.75$) | 51.0% | 11.9 cm/s | 7–9 cm/s | $J_3$ swing speed |
| **8× SG90 + 4× MG90S (6 V)** | Trot ($\beta=0.50$) | **76.5% (Viable)** | 35.6 cm/s | 18–25 cm/s | $J_3$ swing speed |

> **Note on Crawl CM Shifting:** If the body CM is not shifted horizontally toward the 3-leg support triangle centroid ($\approx 30\text{ mm}$) prior to lifting the swing leg, the supporting diagonal pair temporarily carries the entire weight ($f_{i,z} = Mg/2$), causing Crawl peak torques to match Trot.

### 6.3 Engineering Justification: Hybrid 8× SG90 + 4× MG90S
* **Why SG90 for $J_{i,1}$ and $J_{i,3}$:** Across all gaits, $|\tau_{i,1}| \le 0.71\text{ kgf}\cdot\text{cm}$ and $|\tau_{i,3}| \le 0.54\text{ kgf}\cdot\text{cm}$, remaining within the SG90's safe continuous operating envelope ($\le 0.72\text{ kgf}\cdot\text{cm}$, or $\approx 45\%$ of stall). Retaining SG90 at the distal tibia joint keeps leg inertia and total cost low.
* **Why MG90S at 6 V for $J_{i,2}$:** The femur joint $J_{i,2}$ carries the full horizontal moment arm $d_i f_{i,z}$. Upgrading only the four $J_{i,2}$ actuators to metal-gear MG90S servos (powered at **6 V** via the dedicated UBEC) raises stall torque from $1.6$ to $2.2\text{ kgf}\cdot\text{cm}$ ($+37.5\%$), cuts deadband in half ($10\text{ }\mu\text{s} \to 5\text{ }\mu\text{s}$), reduces gear backlash for sharper VIO/SLAM imagery, and prevents nylon gear stripping during Trot touchdown impacts—while adding only $\approx 18\text{ g}$ total mass located close to the body CM.

---

## 7. Electrical, Embedded Firmware, and ROS 2 Architecture

### 7.1 Power Distribution Topology and Electrical Connection Diagrams

The complete power distribution, single shared power input connector, 3.3 V I2C bus, and 12-channel servo wiring are illustrated in the electrical schematic (compiled to `electrical_connection_diagrams.pdf` in the project root from [`electrical_connection_diagrams.tex`](./electrical_connection_diagrams.tex) via `cmake -B build && cmake --build build`).

```text
[2x Lithium Battery Holder (7.4-8.4V)] --(Plug)--+
                   OR (connect ONE at a time)    +==> [Shared Power Input (XT30 / DC Jack)]
[External 9V-12V DC Supply (3-5A)] ------(Plug)--+       |
                                                         +---> [UBEC 5V/6V 5A] ---> [1000uF Cap] ---> PCA9685 V+ (12 Servos)
                                                         |
                                                         +---> [Mini-360 5V 2A] ---> ESP32-S3 (5V pin)
                                                         |                              └──> ESP32-S3 3.3V out ---> PCA9685 VCC, IMU VDD, OLED VCC
                                                         |
                                                         +---> [10k / 4.7k Divider] ---> ESP32-S3 ADC Pin (Input Voltage Sense)
```

#### Single Shared Power Input (2× Lithium Battery Holder *or* External 9 V Supply)
To keep the power circuitry simple, efficient, and foolproof—with **no diodes and zero voltage drop**—the robot uses **one single chassis power input connector** (either an **XT30** pair or a **5.5×2.1 mm DC barrel jack**):

* **Untethered Mode (Battery):** Wire the **2× 18650 lithium battery holder** (or a 2S LiPo pack) to a matching plug and plug it directly into the shared power input connector (7.4 V nominal / 8.4 V fully charged).
* **Tethered Bench Mode (9 V–12 V Adapter):** Unplug the battery holder and plug an **external 9 V–12 V DC power supply (rated 3 A–5 A)** fitted with the same connector into that exact same input. *(Note: Do not use a rectangular 9 V PP3 alkaline battery—it cannot deliver the 3–5 A peaks required by 12 servos.)*
* **Why This Is Safe:** Because both the battery holder and the external 9 V power supply mate to the **same physical connector**, it is impossible to connect both at once—completely eliminating the risk of back-feeding the lithium cells without needing any extra switching circuitry.

**Critical Electrical Design Rules:**
* **Separate `V+` and `VCC` on the PCA9685:** The high-current servo rail from the UBEC (5 V or 6 V) connects *only* to the PCA9685 `V+` terminal block. The PCA9685 logic supply (`VCC`), ICM-20948 (`VDD`), and SSD1306 OLED (`VCC`) **must be powered from 3.3 V** (from the ESP32-S3 3.3 V regulator) so that the shared I2C `SDA`/`SCL` pull-up resistors stay at 3.3 V. Powering `PCA9685 VCC` from 5 V would pull the I2C bus to 5 V and risk damaging the 3.3 V-only ESP32-S3 and ICM-20948.
* **Star Grounding:** All grounds (`GND`)—battery, bench supply, UBEC, Mini-360, PCA9685, ESP32-S3, and IMU—must meet at a single star-ground node near the regulators so high-current servo return spikes do not couple into the I2C bus or IMU analog front-end.
* **Servo Voltage Note:** When running the UBEC at **6 V** to maximize MG90S torque, note that SG90 servos are nominally rated for 4.8 V–6.0 V; verify that the specific SG90 batch does not overheat at 6.0 V during sustained bench tests, or set the UBEC to 5.0 V when running Crawl-only missions.

### 7.2 I2C Bus and PCA9685 Channel Allocation
* **Shared I2C Bus (400 kHz Fast Mode):** Connects ESP32-S3 `SDA`/`SCL` to:
  * **PCA9685:** Default address `0x40` (all 12 channels updated in $< 1.5\text{ ms}$ via auto-increment register writes).
  * **ICM-20948:** Default address `0x68` (or `0x69` if `AD0` is pulled high).
  * **OLED 0.96" (`SSD1306`):** Default address `0x3C` (refreshed at ~10–15 Hz on Core 0 via a FreeRTOS I2C mutex for animated eyes and boot IP/battery status, without delaying the 50 Hz servo/IMU loop).
* **Recommended PCA9685 Channel Map (Channels 0–11):**
  * Leg 1 (FL): Ch `0` ($J_{1,1}$), Ch `1` ($J_{1,2}$), Ch `2` ($J_{1,3}$)
  * Leg 2 (FR): Ch `3` ($J_{2,1}$), Ch `4` ($J_{2,2}$), Ch `5` ($J_{2,3}$)
  * Leg 3 (RL): Ch `6` ($J_{3,1}$), Ch `7` ($J_{3,2}$), Ch `8` ($J_{3,3}$)
  * Leg 4 (RR): Ch `9` ($J_{4,1}$), Ch `10` ($J_{4,2}$), Ch `11` ($J_{4,3}$)
* **Hardware Safety Cutoff (`OE`):** Connect the PCA9685 active-low Output Enable (`OE`) pin to an ESP32-S3 GPIO (with an external 10 kΩ pull-up resistor so servos remain disabled during boot/reset until firmware explicitly enables them).

### 7.3 Dual-Core ESP32-S3 Firmware Architecture (FreeRTOS)
To prevent high-bandwidth camera traffic from introducing jitter into the real-time gait and IK loop, FreeRTOS tasks are strictly pinned to separate 240 MHz Xtensa LX7 cores:

* **Core 0 — Networking and Vision Pipeline:**
  * 2.4 GHz Wi-Fi 802.11n stack.
  * OV2640 DVP DMA capture into 8 MB PSRAM with hardware JPEG compression (`VGA 640×480` or `QVGA 320×240`, `jpeg_quality = 10–12`, locked maximum exposure to minimize motion blur during locomotion).
  * Raw UDP socket streaming of JPEG frames + monotonic hardware microsecond timestamps directly to the offboard PC ($\approx 3\text{--}5\text{ Mbps}$ at 25 FPS).

* **Core 1 — Real-Time Control and Telemetry (micro-ROS):**
  * **micro-ROS (XRCE-DDS over UDP):**
    * *Subscribes:* `/joint_commands` (`sensor_msgs/JointState` or `Float32MultiArray` for direct 12-servo calibration/positioning) and `/cmd_vel` (`geometry_msgs/Twist` for onboard gait + IK velocity control).
    * *Publishes:* `/imu/data_raw` (`sensor_msgs/Imu` at 100–200 Hz), `/imu/mag` (`sensor_msgs/MagneticField`), and `/battery_state` (`sensor_msgs/BatteryState` at 1 Hz).
  * **Deterministic 50 Hz Control Loop:** Polls the ICM-20948, advances the gait phase $\Phi(t)$, evaluates analytic IK (Section 4.3), and writes all 12 PCA9685 channels over 400 kHz I2C.
  * **Battery Monitoring and Undervoltage Protection:** Samples the 2S battery voltage via the 10 kΩ / 4.7 kΩ divider:

$$
V_{\text{ADC}} = V_{\text{bat}} \cdot \frac{4.7}{10 + 4.7} \approx 0.3197\,V_{\text{bat}} \le 2.69\text{ V at } 8.4\text{ V full charge}
$$

    If $V_{\text{bat}} < 6.6\text{ V}$ (3.3 V/cell under load), firmware drives the PCA9685 `OE` pin HIGH to immediately disable all 12 servos and protect the LiPo pack from over-discharge.

### 7.4 Offboard PC ROS 2 Pipeline
* **micro-ROS Agent:** Bridges XRCE-DDS UDP packets from ESP32-S3 Core 1 into the standard ROS 2 DDS graph (compatible with both **ROS 2 Jazzy** and **ROS 2 Kilted** on Ubuntu 24.04).
* **Camera UDP Bridge Node:** Receives raw JPEG UDP packets from Core 0 and republishes them as `sensor_msgs/CompressedImage` + `sensor_msgs/CameraInfo` with timestamps aligned to the IMU clock domain.
* **VIO / SLAM:** Runs **OpenVINS** or **ORB-SLAM3**, fusing `/camera/image_raw/compressed` and `/imu/data_raw` to estimate 6-DoF robot pose and build a sparse/dense map.
* **Teleoperation:** Pairs an **8BitDo Bluetooth controller** directly to the offboard PC (avoiding 2.4 GHz Wi-Fi/BLE radio contention on the ESP32-S3), running `joy_node` + `teleop_twist_joy` to publish `/cmd_vel`.

### 7.5 Network State Machine and Operating Modes
Because the ESP32-S3 shares a single 2.4 GHz radio between Wi-Fi and Bluetooth Low Energy (BLE 5.0), both radios are **never active simultaneously**. Instead, firmware runs a deterministic 3-state connectivity flow with **Wi-Fi (ROS 2 / VIO) as the default**:

```text
[Power On]
    │
    ▼
[1. WiFiMulti Auto-Connect (15 s timeout)] ──(Known SSID found)──► [MODE A: ROS 2 / VIO (Default)]
    │                                                               • Wi-Fi ON, BLE OFF
    │ (No known network in 15 s)                                    • mDNS: spider.local
    ▼                                                               • micro-ROS UDP + Camera UDP
[MODE B: Standalone BLE Fallback]
    • Wi-Fi OFF, BLE 5.0 ON
    • Accepts direct Android App commands (vx, vy, wz, gait)
    • Optional: App can push new Wi-Fi SSID/password over BLE ──► Save to NVS & Reboot

[Trigger Anytime: Hold onboard BOOT (GPIO 0) button for 3 s]
    ▼
[MODE C: Wi-Fi Setup Captive Portal (3 min timeout)]
    • Broadcasts temporary AP "SpiderRobot-Setup"
    • Phone/PC browser selects new lab/home Wi-Fi + ROS 2 Agent IP ──► Save to NVS & Reboot
```

* **Zero-USB Portability:** Saved credentials (home Wi-Fi, lab Wi-Fi, phone mobile hotspot) persist in non-volatile flash (NVS). At home or in the lab, the robot boots directly into **Mode A (Wi-Fi / ROS 2)**; away from known networks, it automatically falls back after 15 s to **Mode B (BLE)** so it can be walked immediately from an Android phone without losing phone internet.
* **Registering a New Network:** Either hold the ESP32-S3's built-in `BOOT` button for 3 s to open the `SpiderRobot-Setup` captive portal (`WiFiManager`), or send new Wi-Fi credentials from the Android app while in Mode B.

### 7.6 Firmware Development & Flashing Toolchain (Ubuntu 24.04 + PlatformIO)
* **IDE & Build System:** **VS Code + PlatformIO** using the `espressif32` platform and `arduino` framework (which runs natively on FreeRTOS, exposing `xTaskCreatePinnedToCore()` for strict Core 0 / Core 1 task pinning).
* **Flashing Interface:** Direct **USB-C data cable** to the ESP32-S3-CAM's onboard USB-serial port (no external FTDI programmer required; flashed via `esptool.py` automatically by PlatformIO).
* **Example `platformio.ini` Configuration (ROS 2 Kilted / Jazzy):**
  ```ini
  [env:esp32-s3-cam]
  platform = espressif32
  board = esp32-s3-devkitc-1
  framework = arduino
  board_build.arduino.memory_type = qio_opi
  board_microros_distro = kilted        ; or 'jazzy' — must match PC micro-ROS Agent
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

---

## 8. Calibration, Bring-Up, and Safety Checklist

1. **Power-Rail Verification (No Servos Connected):** Plug the 9 V external supply into the shared power input connector and measure the Mini-360 output (5.0 V), ESP32-S3 3.3 V rail (3.3 V), and UBEC output (5.0 V or 6.0 V) before connecting the PCA9685 `V+` terminal or servos. Verify polarity on the 2× lithium battery holder plug before inserting cells.
2. **I2C Bus Scan:** Verify the ESP32-S3 detects `0x40` (PCA9685), `0x68`/`0x69` (ICM-20948), and `0x3C` (SSD1306 OLED) at 400 kHz with no bus errors.
3. **Neutral-Pose Servo Calibration ($\theta_{0,i,j},\; s_{i,j}$):** Command all 12 channels to $90^\circ$ ($1500\text{ }\mu\text{s}$) *before* attaching servo horns, mount the horns as close as possible to the mechanical zero configuration ($q_{i,1} = q_{i,2} = q_{i,3} = 0$), and fine-tune per-joint offsets $\theta_{0,i,j}$, direction signs $s_{i,j}$, and software limits $[\theta_{\min,i,j},\; \theta_{\max,i,j}]$ via `/joint_commands`.
4. **Undervoltage Cutoff Test:** On the bench supply, lower the input voltage below 6.6 V and confirm `/battery_state` reports the drop and the firmware drives PCA9685 `OE` HIGH to cut servo power.
5. **Camera–IMU Calibration (for VIO/SLAM):** Calibrate OV2640 lens intrinsics (especially distortion for the 160° wide-angle lens), ICM-20948 gyro/accel biases, and the camera-to-IMU extrinsic transform + time offset (e.g., using *Kalibr*) prior to running OpenVINS or ORB-SLAM3.
