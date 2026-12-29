# Electronics Lab Equipment, Tools & Bench Consumables

This guide lists the benchtop test equipment, soldering/assembly tools, wiring, connectors, and standard passive/protection component kits needed to assemble, wire, test, and debug the 12-DoF Spider Quadruped (and future robotics prototypes).

Standard lab passives and bench tools were moved out of the main project BOM in [`README.md`](../README.md) into the sections below so you can stock them in bulk for your lab.

---

## 1. Test & Measurement Equipment

| Item | Why You Need It Here | Est. Price (BRL) | Priority |
| :--- | :--- | :---: | :---: |
| **Digital Multimeter** *(auto-ranging, True RMS, fast continuity beep, 10 A DC — e.g., AstroAI TRMS 4000, UNI-T UT33A+, or UNI-T UT139C)* | Essential to verify XL4015 (`5.0 V`/`6.0 V`), Mini-360 / MP1584EN (`5.00 V`), ESP32 `3.3 V` rail, P4 center-positive polarity, star-ground continuity, and 18650 cell voltages (`4.20 V` max) before powering anything | 100–250 | **Essential** |
| **3-Channel CCPM Servo Tester** *(Manual / Neutral `1500 µs` / Auto-Sweep, `4.8–6.0 V` input ONLY)* | Quickly center all 12 servos to `90°` and spot defective SG90/MG90S units on the bench before writing any firmware | 15–35 | **Highly Recommended** |
| **18650 Dual Charger (2 independent channels, 5 V USB)** *(e.g., LiitoKala Lii-202 / Lii-PD2, VariCore 2-slot, or XTAR MC2)* | Safely charges both 18650 cells independently to `4.20 V` with accurate cutoff (plug into any `5 V / 2 A` phone charger) | 60–100 | **Essential** *(if using 18650)* |
| **Alligator Clip Test Leads (10-pack)** | Hands-free multimeter probing and temporary bench power hookups | 15–25 | **Highly Recommended** |
| **Variable Bench Power Supply (0–30 V, 5 A w/ current limit)** | Safer alternative to a fixed 12 V adapter: limits current during first power-up to prevent magic smoke on shorts | 250–450 | *Optional (great for a robotics lab)* |
| **8-Channel USB Logic Analyzer (24 MHz, Saleae clone)** | Inspects 400 kHz I2C bus traffic (`PCA9685`, `IMU`, `OLED`) and 50 Hz PWM pulses using PulseView | 40–70 | *Optional (debugging)* |

---

## 2. Soldering & Mechanical Assembly Tools

| Item | Why You Need It Here | Est. Price (BRL) | Priority |
| :--- | :--- | :---: | :---: |
| **Soldering Iron (60 W+, temp-controlled)** *(e.g., Hikari Power / TS100 / Pinecil)* | Soldering XL4015 + Mini-360/MP1584EN power bus, decoupling capacitors, voltage divider, perfboard tracks, and header pins | 70–250 | **Essential** |
| **Solder Wire (60/40 or 63/37 rosin-core, 0.8–1.0 mm) + Flux Paste** | Clean, reliable solder joints on high-current power wiring and perfboard | 25–50 | **Essential** |
| **Desoldering Pump + Desoldering Wick** | Fixing wiring mistakes or salvaging headers/components | 20–40 | **Essential** |
| **Wire Stripper + Flush Side Cutters + Precision Tweezers** | Stripping `0.50–0.75 mm²` wires, cutting female pin headers cleanly, trimming zip ties and component leads | 50–100 | **Essential** |
| **Precision Screwdriver Set (PH00, PH0, PH1 + Hex 1.5/2.0/2.5 mm)** | Assembling M1.6, M2, and M3 fasteners + servo horns | 35–80 | **Essential** |
| **Small Drill Bit (`2.0 mm`) / Needle File Set** | Cleaning up tight FDM PLA holes (`s_hold`, `tibia_r`) and lightly sanding `coxa` pockets for MG90S fitment | 15–35 | **Highly Recommended** |
| **Helping Hands / Mini PCB Vise + Heat-Shrink Gun (or lighter)** | Holding perfboard and connectors steady while soldering; shrinking insulation sleeves | 35–80 | **Highly Recommended** |

---

## 3. Wiring, Connectors, Prototyping & Mounting Consumables

| Item | Specific Need & Practical Tips | Est. Price (BRL) |
| :--- | :--- | :---: |
| **Flexible 100% Copper Stranded Wire — `0.50 mm²` (`20 AWG`) or `0.75 mm²` (`18 AWG`), Red & Black** | High-current power bus (`P4 → XL4015 → PCA9685 V+` & Star Ground). Local electrical stores sell `0.50–0.75 mm²` by the meter (~BRL 2–3/m), or buy 10 m red+black online (~BRL 28). *Avoid CCA (copper-clad aluminum) car audio wire.* | 6–33 |
| **DuPont Jumper Wires Kit — 120 pcs (`40 M-M`, `40 M-F`, `40 F-F`, `10 cm`)** | `F-F` and `M-F` `10 cm` jumpers are essential for connecting ESP32, PCA9685, IMU, and OLED directly inside the compact chassis without a breadboard *(signal/3.3 V logic only — never servo power!)* | 20–28 |
| **Breadboard (830 pts) + Perfboard (`5×7 cm` universal fenolite PCB)** | Breadboard for Phase 1 bench testing; perfboard for final power distribution / Star Ground / voltage divider (reinforce 5 A tracks on perfboard with a bare `0.5–0.75 mm²` copper wire tinned across the pads) | 20–40 |
| **2.54 mm Pin Headers — `1×40` Male Straight (`180°`) + `1×40` Female Straight (`180°`)** *(optional: `1×40` Male `90°`)* | Removable sockets on perfboard so ESP32 / IMU / OLED can be unplugged cleanly (easy swap from ESP32-WROOM-32 to ESP32-S3-CAM later). *Skip `2×40` male and `90°` female headers.* | 20–40 *(10-packs)* |
| **KRE Screw Terminal Blocks (`2-pin` & `3-pin`, `5.08 mm` pitch)** | Solder onto perfboard to clamp power/battery wires securely without permanent solder joints | 15–25 |
| **WAGO 221 Lever Connectors (`2-way` & `3-way`)** | Instant solderless bench Star Grounding and power-supply swapping during testing | 15–25 |
| **Heat-Shrink Tubing — `3–4 mm` (or `1.5–8 mm` assorted kit)** | Insulating power splices and resistors (`1.6 mm` alone is too tight for `18–20 AWG` power splices) | 15–25 |
| **Nylon M2 & M3 Standoffs / Spacers Kit** | Stacking and insulating ESP32, PCA9685, and perfboard cleanly inside the chassis without shorts | 25–40 |
| **Small Nylon Zip Ties (`100 mm`) + Double-Sided Foam Tape + Kapton / 3M Electrical Tape** | Managing 12 servo wires; vibration-damping foam tape under IMU and XL4015; heat-resistant insulation | 15–30 |
| **Verified USB Data Cables (USB-C and/or Micro-USB)** | Flashing firmware & serial monitor (avoid charge-only cables!) | 15–30 |

---

## 4. Standard Electronic Components (Lab Stock Used by This Robot)

Keep these in multi-value kits in your lab — the **bold** values are the exact ones required for this spider robot:

| Component Kit | Exact Values Needed & Engineering Notes | Est. Kit Price (BRL) |
| :--- | :--- | :---: |
| **Power Connectors — P4 (`5.5×2.1 mm`) 5 A Screw-Terminal Pair** *(future high-current alt.: XT60 / XT30)* | **1× Female + 1× Male** (5 A rated, center-positive) for the single shared power input (`12 V` bench supply or `2× 18650` holder). **Avoid `DC-005` breadboard P4 modules (rated only 1 A).** | 6–20 *(pair / kit)* |
| **Electrolytic Capacitors Kit (`10 µF`–`1000 µF`, 16–25 V) + Ceramic `100 nF` (`104`)** | **1× 1000 µF (10–16 V)** across PCA9685 `V+`/`GND` (servo spikes) + **1× 220–470 µF (10–16 V)** on Mini-360/MP1584EN `5 V` output (ESP32 stability) + `100 nF` for sensor noise filtering | 15–35 *(assorted kits)* |
| **1% Metal Film Resistors Kit (`1/4 W`, 300–600 pcs)** | **1× 10 kΩ + 1× 3.3 kΩ (1%)** for 12 V-safe 2S battery ADC divider; **1× 10 kΩ** pull-up for PCA9685 `OE` pin | 20–30 *(assorted kit)* |
| **Diodes — `1N4007` (1 A) + Schottky 5 A (`SR560` / `SB560`)** | `1N4007` (`1 A`) is great for logic lines and small relay/motor flyback on the bench, **not** for the 5 A main servo bus; use **5 A Schottky** (`SR560`/`SB560`) if adding reverse-polarity protection on the robot's power input | 10–25 |
| **Mini Power Switch (SPST Toggle/Rocker, ≥ 5 A DC)** | **1×** accessible main chassis power cutoff switch | 10–20 *(pack)* |
| **LEDs (`3 mm`/`5 mm`) + Tactile Push-Buttons (`6×6 mm`) + `3.3 V ↔ 5 V` Logic Level Shifters** | Quick hardware debug indicators/buttons and safe I2C interfacing whenever mixing 5 V Arduinos with 3.3 V sensors | 15–30 |
