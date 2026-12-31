# Lesson 4: Hardware-Free Core Algorithms (`FaceRig`, `LegKinematics`, `GaitEngine`)

This lesson explains **Layer 3 (`core/`)**—the brain of the spider robot.

### The Golden Rule of `core/`
**Zero hardware headers!** None of the files in `firmware/include/core/` or `firmware/src/core/` include `<Arduino.h>`, `<Wire.h>`, `Adafruit_*`, or ROS 2 headers. Because they depend only on standard C/C++ (`<stdint.h>`, `<math.h>`):
1. They compile identically for **Arduino UNO** (`avr-g++`), **ESP32** (`xtensa-esp32-elf-g++`), and **Linux desktop** (`g++`) for fast unit testing.
2. When you migrate to **ESP32 + ROS 2 / micro-ROS**, you reuse `FaceRig`, `LegKinematics`, and `GaitEngine` **verbatim**.

---

## 1. `FaceRig` — Fixed-Point Parametric 4-Eye Animation Engine

**Files:** [`firmware/include/core/FaceRig.hpp`](../include/core/FaceRig.hpp) & [`firmware/src/core/FaceRig.cpp`](../src/core/FaceRig.cpp)

### What Problem It Solves
Drawing hardcoded pixel bitmaps for every facial expression wastes Flash memory and produces jerky transitions. `FaceRig` models each of the 4 spider eyes as a compact **10-byte parametric struct (`EyeState`)** using integer percentages (`-100..+100`) and smoothly interpolates between any two expressions in real time—with **zero floating-point math**!

### Inner Workings
* **Compact State (`EyeState` & `FaceState`):** 4 eyes × 10 bytes = **40 bytes** per face (`m_current` + `m_target` = only 80 bytes of SRAM!).
* **Unit-Disk Pupil Clamping (`clampEyeState` + `intSqrt`):**
  If both `pupil_x = 100` and `pupil_y = 100`, the diagonal magnitude is $\sqrt{100^2 + 100^2} = 141 > 100$, which would push the pupil into the rounded corner of the eye. `clampEyeState()` computes $\sqrt{x^2 + y^2}$ using a fast bit-shifting **integer square root (`intSqrt`)** (no `float` math on AVR!) and projects $(x, y)$ back onto the radius-100 circle.
* **25% Exponential Ease-Out (`stepI8` / `stepU8`):**
  Each frame (`25 FPS`, `40 ms`), every parameter steps toward `m_target` by `diff / 4` (25% of remaining distance), snapping to `tgt` once `|diff| <= 3`. This produces smooth, organic deceleration (`~0.35 s` transition) using only integer subtraction and bit-shifts.
* **7-Frame Natural Blink (`evalBlink`):**
  Lookup curve `{1, 3, 4, 4, 3, 1, 0}` closes eyelids rapidly, holds closed for 2 frames (`80 ms`), and re-opens smoothly—composited on top of *any* active emotion or Rig Studio pose.
* **Auto Choreography (`pickAutoMood`):**
  Maps a wrapping `uint8_t m_frame` (`0..255`) into 10 sequential expression slots (`(frame * 10) / 256`), cycling through gaze shifts, blinks, and all 10 emotion presets (`Neutral`, `Happy`, `Angry`, `Sad`, `Confused`, `Excited`, `Crazy`, `Focused`, `Sleepy`, `Suspicious`) seamlessly forever.

---

## 2. `LegKinematics` — Reference Frames, Forward Kinematics & Analytic IK

**Files:** [`firmware/include/core/LegKinematics.hpp`](../include/core/LegKinematics.hpp) & [`firmware/src/core/LegKinematics.cpp`](../src/core/LegKinematics.cpp)

### Coordinate Conventions (Right-Hand Rule)
* **Body Frame $\mathcal{F}_B$ (FLU, origin at CM):** $+x_B$ Front, $+y_B$ Left, $+z_B$ Up.
* **4 Leg Frames $\mathcal{F}_{0,i}$ (origin at shoulder $J_{i,1}$):** Related to $\mathcal{F}_B$ by mounting offset $o_i = [\pm a_x, \pm a_y, 0]^T$ and pure Z-rotation $\psi_i$:
  * **Leg 1 (FL) & Leg 2 (RL):** $\psi = +90^\circ$ ($+x_{0,i}$ points Left)
  * **Leg 3 (FR) & Leg 4 (RR):** $\psi = -90^\circ$ ($+x_{0,i}$ points Right)
* **Joint Angles ($q_{i,1}, q_{i,2}, q_{i,3}$):**
  * At `(0°, 0°, 0°)`, the leg is completely stretched horizontally along $+x_{0,i}$.
  * $+q_{i,1}$ is CCW viewed from above (around $+z_{0,i}$).
  * In the side view ($x_{0,i}\text{--}z_{0,i}$), $+y_{0,i}$ points **into the screen ($\otimes$)**. By the right-hand rule, **positive $q_{i,2}, q_{i,3}$ is clockwise** (closing downward toward the belly, $-z$), and **negative is counter-clockwise** (opening upward, $+z$).

### How `solveLocalIk` Works Internally
Given a target foot position $(x, y, z)$ in $\mathcal{F}_{0,i}$:
1. **Coxa Yaw ($q_1$):** $r = \sqrt{x^2 + y^2}$, $\quad q_1 = \operatorname{atan2}(y, x)$.
2. **Planar 2-Link Reduction:** Subtract the coxa offset $L_1$: $d = r - L_1$, and define downward depth $z_{\text{down}} = -z$ (positive below shoulder), with squared reach $D^2 = d^2 + z_{\text{down}}^2$.
3. **Safe Workspace Projection (Zero `NaN` Guarantee):**
   The valid 2-link annulus is $[|L_2 - L_3| + 1\text{ mm},\; L_2 + L_3 - 1\text{ mm}]$ (`[24 mm, 132 mm]` for nominal links). If $D$ falls outside this shell, `(d, z_down)` is radially scaled onto the nearest boundary and `solveLocalIk()` returns `false` while still outputting valid, finite angles.
4. **Law of Cosines (Elbow-Up Branch, $q_3 \in [0, 180^\circ]$):**
   $$c_3 = \operatorname{clamp}\!\left(\frac{D^2 - L_2^2 - L_3^2}{2 L_2 L_3},\; -1,\; 1\right), \qquad s_3 = +\sqrt{1 - c_3^2}$$
   $$q_3 = \operatorname{atan2}(s_3, c_3), \qquad q_2 = \operatorname{atan2}(z_{\text{down}}, d) - \operatorname{atan2}(L_3 s_3,\; L_2 + L_3 c_3)$$
5. **Body-Frame Wrapper (`solveBodyIk`):** Transforms a body-frame target $p_i^{(B)}$ into local frame via $p_i^{(0)} = R_z(-\psi_i)(p_i^{(B)} - o_i)$ (`bodyToLocal`), then calls `solveLocalIk()`.

---

## 3. `GaitEngine` — Velocity-Driven Crawl & Trot Locomotion

**Files:** [`firmware/include/core/GaitEngine.hpp`](../include/core/GaitEngine.hpp) & [`firmware/src/core/GaitEngine.cpp`](../src/core/GaitEngine.cpp)

### What Problem It Solves
Simple open-loop sinusoidal servo sweeps cause feet to drag sideways across the floor (high friction, wasted torque, and yaw drift). `GaitEngine` plans **3D Cartesian foot trajectories** in the body frame $\mathcal{F}_B$ from a commanded body velocity twist $(v_x, v_y, \omega_z)$, then solves exact analytic IK for all 4 legs at 50 Hz.

### Inner Workings of `GaitEngine::update(dt_s, q_out)`
1. **Glitch-Free Incremental Phase Accumulator:**
   ```cpp
   m_phase += dt_s / period_s;
   while (m_phase >= 1.0f) m_phase -= 1.0f;
   ```
   Because phase accumulates incrementally rather than computing `(millis() % period) / period`, changing `m_period_ms` live with `↑`/`↓` arrows speeds up or slows down the gait **smoothly with zero sudden leg jumps**.
2. **Gait Schedules:**
   * **Crawl (`GaitType::Crawl`, $\beta = 0.75$):** 3 legs in stance, 1 leg in swing (`phases = {0.00, 0.25, 0.50, 0.75}` → sequence `RR → FR → RL → FL`). Statically stable.
   * **Trot (`GaitType::Trot`, $\beta = 0.50$):** Alternating diagonal pairs `FL+RR` and `RL+FR` (`phases = {0.00, 0.50, 0.50, 0.00}`). Faster dynamic gait.
3. **No-Slip Stance Stride Calculation:**
   For each leg's nominal foothold $p_{\text{nom}}$ in $\mathcal{F}_B$, a planted foot must move relative to the body at $\dot{p}_{\text{st}} = -(v_B + \omega_B \times p_{\text{nom}})$:
   $$v_{\text{st},x} = -v_x + \omega_z p_{\text{nom},y}, \qquad v_{\text{st},y} = -v_y - \omega_z p_{\text{nom},x}$$
   Multiplying by stance duration $T_{\text{st}} = \beta T$ gives the stride vector $(\Delta x, \Delta y)$, clamped to `kMaxStrideM = 45 mm` so aggressive speed/period combinations never over-stretch the legs.
4. **Stance vs. Swing Trajectory:**
   * **Stance ($\varphi < \beta$):** Linear sweep $\alpha = 0.5 - u_{\text{st}}$ at ground height (`lift = 0`) for constant ground speed without foot slip.
   * **Swing ($\varphi \ge \beta$):** Cycloid horizontal advance $\alpha = -0.5 + u_{\text{sw}} - \frac{\sin(2\pi u_{\text{sw}})}{2\pi}$ (zero horizontal velocity at liftoff & touchdown!) paired with soft vertical clearance $\text{lift} = h \sin^2(\pi u_{\text{sw}})$ (zero vertical impact velocity at touchdown!).
5. **Automatic Crawl CM Sway:**
   When lifting one leg in Crawl mode, shifting all 4 feet horizontally *toward* the lifted leg by `sway_amp * sin(pi * u_sw)` shifts the robot's Center of Mass *away* from the lifted corner into the opposite 3-leg support triangle, preventing tipping!
6. **Final IK Solve:** Evaluates `LegKinematics::solveBodyIk()` for all 4 legs and writes `q_out[0..3]`.
