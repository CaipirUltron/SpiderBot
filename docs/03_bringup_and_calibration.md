# Bench Bring-Up, Calibration, and Safety Checklist

Follow this step-by-step runbook in order when assembling and powering up the robot for the first time. Never connect the ESP32 or servos before completing **Step 1**.

---

## Step 1 — Power-Rail & Polarity Verification (No Servos / No ESP32 Connected)

1. **Check 18650 cells (before first charge):** Measure each new cell with your multimeter in DC V. Healthy cells arrive around `3.6–3.8 V` (do not use cells below `2.5 V`). Charge both to `4.20 V` in your dual-channel charger (VariCore / LiitoKala).
2. **Verify P4 bench supply polarity:** Confirm your external `12 V` (`2 A–5 A`) P4 plug is **center-positive** (`+12 V` inside barrel, `GND` outside) with the multimeter. Wire the 2× 18650 holder's P4 male plug with the **exact same center-positive polarity**.
3. **Check Star Ground continuity:** With power **OFF**, use the multimeter continuity beep mode to confirm the P4 `(-)` terminal, XL4015 `IN-`, and Mini-360/MP1584EN `IN-` all meet at the single Star Ground node — and confirm **no short** between `+` and `-`.
4. **Tune the regulators (unloaded):** Plug in the `12 V` bench supply (no ESP32, no PCA9685, no servos attached):
   * Dial the **Mini-360 / MP1584EN** output to **`5.00 V`** and immediately lock its trimpot screw with a tiny drop of hot glue or nail polish.
   * Dial the **XL4015** output to **`5.00 V`** (for initial SG90 testing / Crawl) or **`6.00 V`** (for MG90S Trot).
5. **Verify logic rails:** Power off, connect the ESP32 `5V`/`GND` (with the `220–470 µF` decoupling capacitor), power on, and confirm the ESP32's `3.3 V` pin reads **`3.30 V`**. Confirm that `PCA9685 VCC`, `IMU VDD`, and `OLED VCC` are wired **strictly to `3.3 V`** (never `5 V`).

---

## Step 2 — Bench Servo Screening & Neutral Centering (CCPM Servo Tester)

Before bolting any servo into the 3D-printed chassis:
1. Power the **3-channel CCPM servo tester** with **`5.0 V`** from your tuned XL4015 (never `7.4 V` or `12 V` directly!).
2. Test all 12 servos (8× SG90 + 4× MG90S) in **Manual** and **Auto-Sweep** modes to catch dead gears or jittery potentiometers early.
3. Switch to **Neutral mode (`1500 µs` / `90°`)** on every servo before attaching servo horns during mechanical assembly.

---

## Step 3 — Mechanical Assembly Checks (SG90 Chassis + Hybrid MG90S)

* Check [`04_fasteners_and_stl_analysis.md`](./04_fasteners_and_stl_analysis.md) for exact screw sizes and the SG90 `tibia_l` vs `tibia_r` CAD asymmetry (`Ø 2.00 mm` vs `Ø 1.60 mm` servo holes).
* Dry-fit one **MG90S** into `coxa_l` + `femur_1` first; lightly sand the `coxa` pocket if tight and verify the `femur_1` U-arm rotates freely without binding the MG90S shaft.
* Secure servo wires with small zip ties so no cable gets pinched at joint limits.

---

## Step 4 — I2C Bus Scan & Peripheral Verification

1. Flash a minimal I2C scanner sketch via PlatformIO over USB.
2. Verify all 3 devices respond cleanly at **400 kHz** with zero bus errors:
   * `0x40` — **PCA9685**
   * `0x68` *(or `0x69`)* — **MPU-6050** (Phase 1) or **ICM-20948** (Phase 2)
   * `0x3C` — **SSD1306 OLED 0.96"**
3. Verify the PCA9685 **`OE`** pin (with `10 kΩ` pull-up) keeps all 12 servos disabled on boot/reset until firmware explicitly pulls `OE` LOW.

---

## Step 5 — Neutral-Pose Servo Calibration ($\theta_{0,i,j},\; s_{i,j}$)

1. Place the robot on a small stand/box so all 4 legs hang freely in the air.
2. Command all 12 channels to `90°` (`1500 µs`) and mount the horns as close as possible to the mechanical zero configuration ($q_{i,1} = q_{i,2} = q_{i,3} = 0$).
3. Record per-joint offsets $\theta_{0,i,j}$, direction signs $s_{i,j} \in \{-1, +1\}$, and safe software limits $[\theta_{\min,i,j},\; \theta_{\max,i,j}]$ via `/joint_commands` (or Serial CLI) to prevent self-collision.

---

## Step 6 — Undervoltage Cutoff & First Stand-Up

1. **Battery divider & cutoff test:** Verify the ADC reading of the `10 kΩ / 3.3 kΩ` voltage divider matches your multimeter reading of $V_{\text{IN}}$ (`2.98 V` on 12 V bench; `2.08 V` on 8.4 V 2S battery). Confirm that when $V_{\text{bat}} < 6.6\text{ V}$ (3.3 V/cell), firmware drives PCA9685 `OE` HIGH to disable all 12 servos.
2. **First stand-up:** Start on the tethered `12 V` bench supply, command a slow ramp to nominal Crawl stance ($d = 45\text{ mm}$, $z = -65\text{ mm}$), and check XL4015 + servo temperatures before switching to the `2× 18650` battery pack.

---

## Step 7 — Camera–IMU Calibration *(Phase 2 — VIO/SLAM Only)*

Prior to running OpenVINS or ORB-SLAM3 with the ESP32-S3-CAM + ICM-20948:
1. Calibrate OV2640 lens intrinsics and radial/tangential distortion (especially important for the 160° wide-angle lens).
2. Characterize IMU gyro/accel noise densities and random walks (Allan variance).
3. Calibrate the Camera-to-IMU extrinsic transform and time offset using *Kalibr* with an AprilGrid target.
