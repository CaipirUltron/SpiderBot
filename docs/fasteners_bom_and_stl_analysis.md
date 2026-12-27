# Fasteners Bill of Materials (BOM) & 3D STL Hole Analysis (SG90 & MG90 Chassis)

This document summarizes the exact cylindrical screw-hole measurements extracted directly from the original 3D-printed `.stl` files of both *regishsu* spider robot chassis variants in [`cad/`](../cad/) using [`scripts/analyze_stl_holes.py`](../scripts/analyze_stl_holes.py), along with the resulting fastener shopping list (BOM) and practical FDM assembly notes.

---

## 1. Quick Comparison: SG90 vs. MG90 Chassis

| Feature | **SG90 Chassis** (`cad/sg90/files/`) | **MG90 Chassis** (`cad/mg90/files/`) |
| :--- | :--- | :--- |
| **Body pieces** | `body_u` + `body_d` (2 pieces) | `body-u` + `body-m` + `body-d` (3 pieces) |
| **Body structural screws** | **6×** (Ø 2.99 mm CAD, stack **24.6 mm**) | **4×** (Ø 3.39 / 2.79 mm CAD, stack **22.7 mm**) |
| **Recommended body screws** | **6× M3 × 30 mm** (+ 6 nuts) *or* **6× M3 × 25 mm** (flush, no nut) | **4× M3 × 25 mm** (+ 4 nuts optional) |
| **Servo ear holes (12 servos)** | **24×** — mixed Ø **1.59 mm** (`body_u`, `tibia_r`) & Ø **1.99 mm** (`coxa_l/r`, `tibia_l`) | **24×** — uniform Ø **1.59 mm** across all parts |
| **Rear pivot (`s_hold` / `hinge`)** | **16×** — Ø **1.59–1.60 mm**, stack **4.2 mm** (`coxa`, `tibia_l`) / **6.2 mm** (`tibia_r`) | **16×** — Ø **1.59–1.60 mm**, stack **8.2–8.5 mm** |
| **Internal PCB mount (`body-m`)** | None | **4×** Ø **1.60 mm** × 4.0 mm *(optional)* |
| **Servo horn center screws** | **12×** (included with servos, ~M2 × 4 mm) | **12×** (included with servos, ~M2 × 4 mm) |

> **FDM 3D-Printing Tolerance Note:** On typical PLA FDM prints, small vertical/horizontal holes shrink by **0.15–0.30 mm** relative to the nominal CAD diameter.
> * A **Ø 1.59 mm** CAD hole prints at ~1.30–1.45 mm — ideal pilot hole for **M2** (or **M1.7**) self-tapping screws cutting threads directly into PLA.
> * A **Ø 1.99 mm** CAD hole prints at ~1.70–1.85 mm — ideal pilot hole for **M2** (tight/snug) or **M2.2 / M2.5** self-tapping screws (or **M2 machine screw + nut**).

---

## 2. SG90 Chassis Analysis (`cad/sg90/files/`) — *Printed Build*

### 2.1 Part-by-Part Hole Measurements

| STL File | Qty | Dimensions (mm) | Screw Holes (CAD Ø × Depth) | Hole Spacing | Function / Notes | Verification Plot |
| :--- | :---: | :---: | :--- | :---: | :--- | :--- |
| `body_u.stl` | 1 | 107.5 × 84.0 × 9.6 | **6× Ø 2.99 mm** × 9.60 mm<br>**8× Ø 1.59 mm** × 4.50 mm | —<br>28.0 mm | 6 body columns (M3)<br>4× hip servo ($J_1$) ears | [body_u_holes.png](../scripts/plots/sg90/body_u_holes.png) |
| `body_d.stl` | 1 | 107.5 × 83.0 × 15.0 | **6× Ø 2.99 mm** × 15.00 mm | — | 6 body columns (M3); total `body_u`+`body_d` = **24.61 mm** | [body_d_holes.png](../scripts/plots/sg90/body_d_holes.png) |
| `coxa_l.stl` | 2 | 16.3 × 43.5 × 35.1 | **2× Ø 1.99 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 3.00 mm | 28.0 mm<br>6.0 mm | Femur servo ($J_2$) ears<br>`s_hold` rear pivot<br>*(Ø 7.49 & Ø 5.98 are horn/pivot sockets)* | [coxa_l_holes.png](../scripts/plots/sg90/coxa_l_holes.png) |
| `coxa_r.stl` | 2 | 16.3 × 43.5 × 35.1 | **2× Ø 1.99 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 3.00 mm | 28.0 mm<br>6.0 mm | Mirrored `coxa_l` (identical hole specs) | [coxa_r_holes.png](../scripts/plots/sg90/coxa_r_holes.png) |
| `femur_1.stl` | 4 | 37.5 × 67.0 × 12.0 | **0 screw holes** | — | Only 2× Ø 7.49 mm (horn) + 2× Ø 5.98 mm (pivot) | [femur_1_holes.png](../scripts/plots/sg90/femur_1_holes.png) |
| `tibia_l.stl` | 2 | 16.3 × 20.0 × 99.7 | **2× Ø 1.99 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 3.00 mm | 28.0 mm<br>6.0 mm | Tibia servo ($J_3$) ears<br>`s_hold` rear pivot | [tibia_l_holes.png](../scripts/plots/sg90/tibia_l_holes.png) |
| `tibia_r.stl` | 2 | 16.0 × 20.0 × 100.3 | **2× Ø 1.59 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 5.00 mm | 28.0 mm<br>6.0 mm | **CAD asymmetry:** smaller servo holes (1.59 vs 1.99) & thicker `s_hold` boss (5.0 vs 3.0) than `tibia_l`! | [tibia_r_holes.png](../scripts/plots/sg90/tibia_r_holes.png) |
| `s_hold.stl` | 8 | 6.0 × 16.0 × 12.0 | **2× Ø 1.60 mm** × 1.20 mm | 6.0 mm | Rear pivot bracket; bolts onto `coxa` & `tibia` | [s_hold_holes.png](../scripts/plots/sg90/s_hold_holes.png) |

> **Important CAD Asymmetry Found in SG90 (`tibia_l` vs `tibia_r`):**
> In the original *regishsu* SG90 files, `tibia_l.stl` has **Ø 1.99 mm** servo ear holes and a **3.00 mm** `s_hold` wall, whereas `tibia_r.stl` has **Ø 1.59 mm** servo ear holes and a **5.00 mm** `s_hold` wall. Keep this in mind during assembly: an M2 screw will thread tightly into `tibia_r` and more easily into `tibia_l` / `coxa_l` / `coxa_r`.

### 2.2 Fastener Shopping List (BOM) — SG90 Chassis

| Location | Qty | Total Stack-Up | Recommended Fastener | Notes |
| :--- | :---: | :---: | :--- | :--- |
| **Body (`body_u` + `body_d`)** | **6×** | `9.6 + 15.0 = 24.6 mm` | **M3 × 30 mm + M3 nuts** *(or **M3 × 25 mm** without nuts)* | 25 mm barely reaches the bottom face (`0.4 mm` left); use **30 mm** if securing with M3 nuts underneath. |
| **12 Servo Ears** (`body_u` 8×, `coxa` 8×, `tibia` 8×) | **24×** | Servo ear (~2.5 mm) + PLA wall (4.5 mm) = **7.0 mm** | **M2 × 8 mm** (or **M2 × 6 mm**) self-tapping | **Included in SG90/MG90S bags** (each servo comes with 2× ~M2 × 8–10 mm mounting screws). For the 12× Ø 1.99 mm holes (`coxa_l/r`, `tibia_l`), if M2 feels loose on your print, use M2 × 10 mm + M2 nut or M2.2/M2.5 self-tapping. |
| **8× `s_hold` Rear Pivots** (2 per leg × 2 screws) | **16×** | `s_hold` (1.2 mm) + wall (3.0 mm or 5.0 mm) = **4.2 mm** (`coxa`, `tibia_l`) / **6.2 mm** (`tibia_r`) | **M2 × 5 mm** or **M2 × 6 mm** self-tapping *(or **M1.7 × 5–6 mm**)* | **Must buy separately** (not included with servos). Do not use 3 mm (too short — barely 1.8 mm of bite after `s_hold`). |
| **12 Servo Horn Shafts** | **12×** | Horn (~1.5 mm) into servo spline | **~M2 × 4 mm** *(included with servos)* | Use the short center screw from each servo's accessory bag. |

**Practical Buy List for SG90 Build** *(assuming your 12 servos came with their standard bags)*:
* **6× M3 × 30 mm** machine screws + **6× M3 nuts** (for the body; buy 10× for spares)
* **25× M2 × 6 mm** (or **M2 × 5 mm**) self-tapping screws (covers all 16× `s_hold` screws + spares; if your servos did *not* come with ear screws, buy **50× M2 × 6 mm / 8 mm** instead)
* *(Optional backup)* **15× M2 nuts** (in case any of the Ø 1.99 mm servo ear holes on `coxa_l/r` or `tibia_l` strip or print slightly loose)

---

## 3. MG90 Chassis Analysis (`cad/mg90/files/`)

### 3.1 Part-by-Part Hole Measurements

| STL File | Qty | Dimensions (mm) | Screw Holes (CAD Ø × Depth) | Hole Spacing | Function / Notes | Verification Plot |
| :--- | :---: | :---: | :--- | :---: | :--- | :--- |
| `body-u.stl` | 1 | 74.5 × 82.9 × 7.7 | **4× Ø 3.39 mm** × 7.70 mm<br>**8× Ø 1.59 mm** × 3.50 mm | —<br>28.0 mm | 4 body columns (M3 clearance)<br>4× hip servo ($J_1$) ears | [body-u_holes.png](../scripts/plots/mg90/body-u_holes.png) |
| `body-m.stl` | 1 | 74.4 × 56.9 × 8.2 | **4× Ø 3.39 mm** × 1.50 mm<br>**4× Ø 1.60 mm** × 4.00 mm<br>*(+1× side Ø 2.79 mm)* | — | 4 body columns (M3 clearance)<br>Internal PCB mount *(optional)* | [body-m_holes.png](../scripts/plots/mg90/body-m_holes.png) |
| `body-d.stl` | 1 | 74.4 × 82.4 × 13.5 | **4× Ø 2.79 mm** × 13.50 mm<br>*(+1× side Ø 2.79 mm)* | — | 4 body columns (M3 tap-in PLA); total `body-u`+`m`+`d` = **22.70 mm** | [body-d_holes.png](../scripts/plots/mg90/body-d_holes.png) |
| `coxa-b.stl` | 2 | 18.3 × 36.0 × 37.5 | **2× Ø 1.59 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 7.03 mm | 28.0 mm<br>6.0 mm | Femur servo ($J_2$) ears<br>`hinge` rear pivot<br>*(Ø 7.49 & Ø 5.98 are horn/pivot sockets)* | [coxa-b_holes.png](../scripts/plots/mg90/coxa-b_holes.png) |
| `coxa-f.stl` | 2 | 18.3 × 36.0 × 37.5 | **2× Ø 1.59 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 7.03 mm | 28.0 mm<br>6.0 mm | Mirrored `coxa-b` (identical hole specs) | [coxa-f_holes.png](../scripts/plots/mg90/coxa-f_holes.png) |
| `femur.stl` | 4 | 40.2 × 49.5 × 12.0 | **0 screw holes** | — | Only 2× Ø 7.49 mm (horn) + 2× Ø 5.98 mm (pivot) | [femur_holes.png](../scripts/plots/mg90/femur_holes.png) |
| `tibia-b.stl` | 2 | 18.3 × 16.5 × 100.3 | **2× Ø 1.59 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 7.30 mm | 28.0 mm<br>6.0 mm | Tibia servo ($J_3$) ears<br>`hinge` rear pivot | [tibia-b_holes.png](../scripts/plots/mg90/tibia-b_holes.png) |
| `tibia-f.stl` | 2 | 18.3 × 16.5 × 100.3 | **2× Ø 1.59 mm** × 4.50 mm<br>**2× Ø 1.59 mm** × 7.30 mm | 28.0 mm<br>6.0 mm | Mirrored `tibia-b` (identical hole specs) | [tibia-f_holes.png](../scripts/plots/mg90/tibia-f_holes.png) |
| `hinge.stl` | 8 | 5.8 × 16.0 × 12.0 | **2× Ø 1.60 mm** × 1.20 mm | 6.0 mm | Rear pivot bracket; bolts onto `coxa` & `tibia` | [hinge_holes.png](../scripts/plots/mg90/hinge_holes.png) |

### 3.2 Fastener Shopping List (BOM) — MG90 Chassis

| Location | Qty | Total Stack-Up | Recommended Fastener | Notes |
| :--- | :---: | :---: | :--- | :--- |
| **Body (`body-u` + `body-m` + `body-d`)** | **4×** | `7.7 + 1.5 + 13.5 = 22.7 mm` | **M3 × 25 mm** (+ 4× M3 nuts optional) | Clean M3 clearance in `body-u`/`body-m` (Ø 3.39 mm) and M3 self-threading in `body-d` (Ø 2.79 mm). |
| **12 Servo Ears** (`body-u` 8×, `coxa` 8×, `tibia` 8×) | **24×** | Servo ear (~2.5 mm) + PLA wall (3.5–4.5 mm) = **6.0–7.0 mm** | **M2 × 6 mm** or **M2 × 8 mm** self-tapping | **Included in SG90/MG90S bags**. |
| **8× `hinge` Rear Pivots** (2 per leg × 2 screws) | **16×** | `hinge` (1.2 mm) + `coxa`/`tibia` (7.0–7.3 mm) = **8.2–8.5 mm** | **M2 × 6 mm** or **M2 × 8 mm** self-tapping *(or **M1.7 × 6–8 mm**)* | **Must buy separately**. |
| **Internal PCB (`body-m`)** *(optional)* | **4×** | 4.0 mm | **M2 × 4 mm** or **M2 × 6 mm** | Optional depending on electronics mounting. |
| **12 Servo Horn Shafts** | **12×** | Horn (~1.5 mm) into servo spline | **~M2 × 4 mm** *(included with servos)* | From servo accessory bags. |

---

## 4. Reproducing This Analysis

To re-run the hole detection and regenerate all annotated orthographic plots:

```bash
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/sg90 cad/sg90/files/*.stl
python3 scripts/analyze_stl_holes.py --plot-dir scripts/plots/mg90 cad/mg90/files/*.stl
```
