# Mechanical Structure (Custom v2 Parametric Chassis)

This document describes the mechanical design, key engineering improvements, part inventory, and bench alignment of the robot's custom **v2 parametric leg chassis** located in [`cad/v2_custom/`](../cad/v2_custom/).

The mechanical architecture is based on the original open-source *regishsu* SG90 ([`cad/sg90/`](../cad/sg90/)) and MG90 ([`cad/mg90/`](../cad/mg90/)) spider chassis, redesigned from scratch as parametric Python CAD (`build123d`) exporting analytic `.step` solids and print-ready `.stl` meshes.

![Assembled 12-DoF Spider Quadruped Chassis](./images/assembly.jpeg)

---

## 1. Key Mechanical Features (v2 Custom Design)

1. **Integrated Rear Pivot Pegs (Eliminates `s_hold`):**
   * The separate `s_hold` rear pivot brackets and their 16 tiny screws are completely eliminated.
   * Both `coxa_*_v2_peg` and `tibia_*_v2_peg` integrate a full-height spine, a `2.00 mm` cantilevered back bridge, and a **`Ø 5.78 mm × 4.20 mm` cylindrical pivot peg** that snaps directly into the `Ø 6.00 mm` pivot bore on `femur_v2`.
   * Leaves **`16.57 mm`** of clear depth behind the servo mounting flange seat — accommodating both **SG90** and **MG90S** servo bodies sliding in cleanly from the shaft side.

2. **Widened U-Shaped Motor Channels (Zero Binding):**
   * **`coxa` ($J_1$ vertical U-bracket):** Inner span widened to **`28.50 mm`** (`4.00 mm` arms, `36.50 mm` total height) so the `~27.0 mm` hip servo slides in without splaying the PLA arms or axially preloading $J_1$.
   * **`femur_v2` ($J_2$ / $J_3$ twin-U channel):** Inner span widened to **`31.00 mm`** (`4.00 mm` side walls, `39.00 mm` total width) to clear both SG90 and MG90S actuators and allow full servo-horn seating with minimal joint friction.

3. **Reinforced Open-Waist Femur Truss:**
   * Preserves the nominal **`55.0 mm`** center-to-center $J_2 \leftrightarrow J_3$ pitch (`67.0 mm` overall length, `12.0 mm` height) with reinforced `3.0 mm` transverse U-bars and `3.5 mm` internal ribs enclosing the central oval window.

4. **Horn Cavities with Retention Pin Holes (Zero Backlash):**
   * Recesses match stock SG90 horns (`Ø 7.50 mm` hub bore, `1.90 mm` recess depth, `18.0 mm` arm length, `R 2.00 mm` tip).
   * Dual **`Ø 1.60 mm` retention pilot holes** (`9.5 mm` and `14.5 mm` from the hub center) along each horn slot in `femur_v2` (2 cavities) and `coxa` (1 cavity) allow locking the plastic servo arms firmly to the printed links.

5. **Wire-Clearance Servo Pockets & M2 Fastener Standardization:**
   * All rectangular servo cutouts (`coxa`, `tibia`) are widened to **`24.30 × 13.00 mm`** so servo cables exit cleanly without being pinched against the PLA wall.
   * All leg servo mounting holes are standardized to **M2** (`Ø 1.85 mm` pilot holes on a `28.00 mm` pitch), eliminating M1.6 fasteners from the leg assembly.

6. **True Parametric Left/Right Symmetry:**
   * `coxa_r_v2_peg` and `tibia_r_v2_peg` are exact geometric mirrors of `coxa_l_v2_peg` and `tibia_l_v2_peg`, eliminating the part asymmetries present in the legacy SG90 files.

---

## 2. Full Leg Assembly Preview

![v2 Custom Leg Orthographic Assembly Views](../cad/v2_custom/previews/full_leg_v2_assembly_views.png)

* **3D Assembly STEP files:** [`cad/v2_custom/assemblies/full_leg_v2_assembly.step`](../cad/v2_custom/assemblies/full_leg_v2_assembly.step) (neutral stance) and [`cad/v2_custom/assemblies/full_leg_v2_extended.step`](../cad/v2_custom/assemblies/full_leg_v2_extended.step) (extended pose).

---

## 3. Printed Part Inventory (`cad/v2_custom/` + Body)

| Part | Qty | Source / Location | Key Dimensions & Role |
| :--- | :---: | :--- | :--- |
| **`femur_v2`** | 4 | [`src/femur_v2.py`](../cad/v2_custom/src/femur_v2.py) · [`.step`](../cad/v2_custom/step/femur_v2.step) · [`.stl`](../cad/v2_custom/stl/femur_v2.stl) | Symmetric twin-U link (`55.0 mm` joint pitch, `31.0 mm` inner span, 2× horn cavities + 2× `Ø 6.0 mm` pivot bores) |
| **`coxa_l_v2_peg`** | 2 | [`src/coxa_l_v2_peg.py`](../cad/v2_custom/src/coxa_l_v2_peg.py) · [`.step`](../cad/v2_custom/step/coxa_l_v2_peg.step) · [`.stl`](../cad/v2_custom/stl/coxa_l_v2_peg.stl) | Left hip-to-femur link (`28.5 mm` $J_1$ U-span, `24.3 × 13.0 mm` $J_2$ pocket, integrated `Ø 5.78 mm` rear peg) |
| **`coxa_r_v2_peg`** | 2 | [`.step`](../cad/v2_custom/step/coxa_r_v2_peg.step) · [`.stl`](../cad/v2_custom/stl/coxa_r_v2_peg.stl) | Exact mirror of `coxa_l_v2_peg` |
| **`tibia_l_v2_peg`** | 2 | [`src/tibia_l_v2_peg.py`](../cad/v2_custom/src/tibia_l_v2_peg.py) · [`.step`](../cad/v2_custom/step/tibia_l_v2_peg.step) · [`.stl`](../cad/v2_custom/stl/tibia_l_v2_peg.stl) | Left lower-leg blade with rounded knee crest (`24.3 × 13.0 mm` $J_3$ pocket, integrated `Ø 5.78 mm` rear peg) |
| **`tibia_r_v2_peg`** | 2 | [`.step`](../cad/v2_custom/step/tibia_r_v2_peg.step) · [`.stl`](../cad/v2_custom/stl/tibia_r_v2_peg.stl) | Exact mirror of `tibia_l_v2_peg` |
| **`body_u` & `body_d`** | 1 + 1 | [`cad/sg90/files/`](../cad/sg90/files/) | Upper & lower chassis plates joined with 6× M3 screws, housing the 4× $J_1$ hip servos |

---

## 4. Neutral-Pose Bench Alignment

Prior to final horn installation, all 12 servos were centered in **Neutral mode (`1500 µs` / `90°`)** using a 3-channel **CCPM Servo Tester** powered at `5 V` via a **USB-A Male DIP breakout** adapter, ensuring symmetric joint excursion across all 3 DoF per leg in the standing pose.

| CCPM Servo Tester (`4.8–6.0 V`) | USB-A Male DIP `5 V` Bench Feed |
| :---: | :---: |
| ![CCPM Servo Tester](./images/servo_tester.webp) | ![USB-A Male DIP Breakout](./images/usb_dip_macho.webp) |
