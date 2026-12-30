# Kinematic Modeling, Gait Generation, and Static Torque Analysis

This document presents the complete mathematical formulation for the 12-DoF Quadruped Spider Robot: coordinate frames, Denavit–Hartenberg (DH) parameters, forward/differential/inverse kinematics, PCA9685 PWM mapping, velocity-driven Crawl and Trot gaits, and static torque validation for the hybrid actuator configuration.

---

## 1. Coordinate Frames, Geometric Conventions, and Kinematic Diagrams

To maintain strict mathematical consistency across all four legs ($i \in \{1, 2, 3, 4\}$ corresponding to **Front-Left, Rear-Left, Front-Right, and Rear-Right**), the following frames and conventions are established:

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
  * **Zero Configuration ($q_{i,1} = q_{i,2} = q_{i,3} = 0$):** All three links ($L_1, L_2, L_3$) are collinear and fully stretched horizontally along $+x_{0,i}$ — pointing straight **Left** ($+y_B$) for Legs 1 & 2, and straight **Right** ($-y_B$) for Legs 3 & 4.
  * **Right-Hand Rule:**
    * **$q_{i,1}$ (about $+z_{0,i}$ Up):** Counter-clockwise (CCW) viewed from above is positive ($+$).
    * **$q_{i,2}, q_{i,3}$ (about $+y_{0,i}$ into the screen $\otimes$ in the $x_{0,i}\text{--}z_{0,i}$ side view):** Clockwise (CW) rotation is positive ($+$), closing the leg **downward toward the robot's belly** ($-z$). Counter-clockwise (CCW) rotation is negative ($-$), opening/lifting the leg **upward** ($+z$). In the standard spider (*elbow-up*) stance, $q_{i,2} < 0$ (femur lifted up) and $q_{i,3} > 0$ (tibia bent down toward the belly).

### 1.1 Leg Mounting Parameters in Body Frame ($\mathcal{F}_B$)

Each leg frame $\mathcal{F}_{0,i}$ is related to the body frame $\mathcal{F}_B$ ($+x_B$ Front, $+y_B$ Left, $+z_B$ Up) by a mounting offset $o_i$ plus a pure rotation $R_z(\psi_i)$ around $+z_B$:

| Leg Index ($i$) | Leg Name | Mounting Offset $o_i = [o_{i,x},\; o_{i,y},\; o_{i,z}]^T$ | Mounting Yaw ($\psi_i$) |
| :---: | :--- | :--- | :---: |
| $1$ | Front-Left (FL) | $[+a_x - c_x,\; +a_y - c_y,\; -c_z]^T$ | $+\frac{\pi}{2}$ ($+90^\circ$) |
| $2$ | Rear-Left (RL) | $[-a_x - c_x,\; +a_y - c_y,\; -c_z]^T$ | $+\frac{\pi}{2}$ ($+90^\circ$) |
| $3$ | Front-Right (FR) | $[+a_x - c_x,\; -a_y - c_y,\; -c_z]^T$ | $-\frac{\pi}{2}$ ($-90^\circ$) |
| $4$ | Rear-Right (RR) | $[-a_x - c_x,\; -a_y - c_y,\; -c_z]^T$ | $-\frac{\pi}{2}$ ($-90^\circ$) |

### 1.2 Denavit–Hartenberg (DH) Parameters of the $i$-th Leg

Using standard DH conventions from the local shoulder frame $\mathcal{F}_{0,i}$ ($J_{i,1}$) to the foot tip ($p_i^{(0)}$), with $\alpha_1 = -\frac{\pi}{2}$ so the pitch axes align with $+y_{0,i}$ (into the page in the side view):

| Link $j$ | Joint | $\theta_j$ | $d_j$ | $a_j$ | $\alpha_j$ |
| :---: | :--- | :---: | :---: | :---: | :---: |
| $1$ | $J_{i,1}$ (Coxa — Yaw) | $q_{i,1}$ | $0$ | $L_1$ | $-\frac{\pi}{2}$ ($-90^\circ$) |
| $2$ | $J_{i,2}$ (Femur — Pitch) | $q_{i,2}$ | $0$ | $L_2$ | $0$ |
| $3$ | $J_{i,3}$ (Tibia — Pitch) | $q_{i,3}$ | $0$ | $L_3$ | $0$ |

### 1.3 Kinematic Diagrams

The vector kinematic diagrams illustrate:
1. **Body + 4 Legs at Zero/Rest Pose (Top View in $\mathcal{F}_B$, $+x_B$ Up, $+y_B$ Left):** CM origin, offset vectors $o_1, \dots, o_4$, mounting yaw offsets ($\psi_{1,2} = +90^\circ$, $\psi_{3,4} = -90^\circ$), local frames $\mathcal{F}_{0,i}$, and $\pm q_{i,1}$ directions.
2. **Single $i$-th Leg at Neutral Stretched Pose (Side View $x_{0,i}\text{--}z_{0,i}$ with $+y_{0,i} \otimes$, and Top View $x_{0,i}\text{--}y_{0,i}$):** Explicit positive (CW / toward belly) and negative (CCW / upward) directions on $q_{i,2}, q_{i,3}$ and $\pm q_{i,1}$.

* **LaTeX Source:** [`diagrams/kinematic_diagrams_body_4_legs_and_single_leg.tex`](./diagrams/kinematic_diagrams_body_4_legs_and_single_leg.tex)
* **Compiled PDF:** [`diagrams/kinematic_diagrams_body_4_legs_and_single_leg.pdf`](./diagrams/kinematic_diagrams_body_4_legs_and_single_leg.pdf) *(generated via `cmake -B build && cmake --build build`; see [`guides/latex_build_guide.md`](./guides/latex_build_guide.md))*

---

## 2. Leg Kinematics (Forward, Differential, and Inverse)

### 2.1 Direct (Forward) Kinematics of the $i$-th Leg

#### Local Shoulder Frame ($\mathcal{F}_{0,i}$)
Given the joint vector $q_i = [q_{i,1},\; q_{i,2},\; q_{i,3}]^T$, let $r_i$ denote the horizontal radial distance from the $z_{0,i}$ axis to the foot tip in $\mathcal{F}_{0,i}$:

$$
r_i(q_{i,2}, q_{i,3}) = L_1 + L_2 \cos(q_{i,2}) + L_3 \cos(q_{i,2} + q_{i,3})
$$

The position of the $i$-th foot tip $p_i^{(0)} = [x_i^{(0)},\; y_i^{(0)},\; z_i^{(0)}]^T$ in $\mathcal{F}_{0,i}$ is:

$$
p_i^{(0)}(q_i) = \begin{bmatrix} r_i \cos(q_{i,1}) \\ r_i \sin(q_{i,1}) \\ -L_2 \sin(q_{i,2}) - L_3 \sin(q_{i,2} + q_{i,3}) \end{bmatrix}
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

### 2.2 Differential Kinematics and Singularities

Differentiating $p_i^{(0)}(q_i)$ with respect to time yields the local foot velocity $\dot{p}_i^{(0)} = J_i^{(0)}(q_i)\,\dot{q}_i$, where the $3 \times 3$ local geometric Jacobian $J_i^{(0)}(q_i) = \frac{\partial p_i^{(0)}}{\partial q_i}$ is:

$$
J_i^{(0)}(q_i) = \begin{bmatrix} -r_i s_1 & (-L_2 s_2 - L_3 s_{23}) c_1 & -L_3 s_{23} c_1 \\ r_i c_1 & (-L_2 s_2 - L_3 s_{23}) s_1 & -L_3 s_{23} s_1 \\ 0 & -L_2 c_2 - L_3 c_{23} & -L_3 c_{23} \end{bmatrix}
$$

using the shorthand $c_1 = \cos(q_{i,1})$, $s_1 = \sin(q_{i,1})$, $c_2 = \cos(q_{i,2})$, $s_2 = \sin(q_{i,2})$, $c_{23} = \cos(q_{i,2} + q_{i,3})$, and $s_{23} = \sin(q_{i,2} + q_{i,3})$.

Because $o_i$ and $\psi_i$ are constant for a rigid chassis, the foot tip velocity $\dot{p}_i \equiv \dot{p}_i^{(B)}$ in the body frame $\mathcal{F}_B$ is:

$$
\dot{p}_i = J_i(q_i)\,\dot{q}_i, \qquad J_i(q_i) = R_z(\psi_i)\,J_i^{(0)}(q_i)
$$

The determinant of the Jacobian is:

$$
\det J_i(q_i) = \det J_i^{(0)}(q_i) = +r_i L_2 L_3 \sin(q_{i,3})
$$

Away from kinematic singularities ($r_i \neq 0$ and $q_{i,3} \notin \{0, \pm\pi\}$, i.e., the leg is neither collapsed onto the $z_{0,i}$ axis nor fully straightened/folded), the required joint angular velocities for a desired foot velocity $\dot{p}_i$ are:

$$
\dot{q}_i = J_i^{-1}(q_i)\,\dot{p}_i = \left(J_i^{(0)}(q_i)\right)^{-1} R_z(-\psi_i)\,\dot{p}_i
$$

### 2.3 Analytic Inverse Kinematics (IK) of the $i$-th Leg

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

4. **Tibia Pitch Angle ($q_{i,3}$, *elbow-up* branch $q_{i,3} \in [0, \pi]$, bent toward belly):**

$$
c_{i,3} = \operatorname{clamp}\!\left(\frac{D_i^2 - L_2^2 - L_3^2}{2 L_2 L_3},\; -1,\; 1\right)
$$

$$
q_{i,3} = \operatorname{atan2}\!\left(+\sqrt{1 - c_{i,3}^2},\; c_{i,3}\right)
$$

5. **Femur Pitch Angle ($q_{i,2}$):**

$$
q_{i,2} = \operatorname{atan2}\!\left(-z_i^{(0)},\; d_i\right) - \operatorname{atan2}\!\left(L_3 \sin(q_{i,3}),\; L_2 + L_3 \cos(q_{i,3})\right)
$$

6. **Physical Servo Angle and PCA9685 PWM Mapping:**
   To account for mirrored left/right servo mounting orientations and mechanical horn zero-offsets, each kinematic angle $q_{i,j}$ (in radians) is mapped to a physical servo angle $\theta_{i,j} \in [0, \pi]$ (i.e., $0^\circ\text{--}180^\circ$):

$$
\theta_{i,j} = \operatorname{clamp}\!\left(\theta_{0,i,j} + s_{i,j}\,q_{i,j},\; \theta_{\min,i,j},\; \theta_{\max,i,j}\right), \qquad s_{i,j} \in \{-1, +1\}
$$

   where $\theta_{0,i,j}$ is the calibrated servo angle corresponding to $q_{i,j} = 0$, $s_{i,j}$ is the mounting direction sign, and $[\theta_{\min,i,j},\; \theta_{\max,i,j}]$ enforces software joint limits to avoid mechanical self-collision.

   The **PCA9685** generates 50 Hz ($T_{\text{PWM}} = 20\text{ ms}$) servo pulses with 12-bit resolution ($4096$ counts per period, $\approx 4.88\text{ }\mu\text{s/count}$). For a servo calibrated to pulse range $[t_{\min},\; t_{\max}]$ (typically $500\text{--}2500\text{ }\mu\text{s}$ across $0\text{--}\pi\text{ rad}$), the 12-bit PWM count written to the PCA9685 channel is:

$$
t_{\text{pulse}}(\theta_{i,j}) = t_{\min} + \frac{\theta_{i,j}}{\pi}\left(t_{\max} - t_{\min}\right), \qquad \text{ticks}_{i,j} = \operatorname{round}\!\left(\frac{t_{\text{pulse}}(\theta_{i,j})}{20000\text{ }\mu\text{s}} \times 4096\right)
$$

---

## 3. Gait Modeling and Velocity-Driven Trajectory Generation

### 3.1 Gait Phase Formulation
A periodic gait is defined by its cycle period $T$, duty factor $\beta \in (0,1)$ (fraction of the cycle each foot spends in ground contact), and per-leg phase offsets $\phi_i \in [0, 1)$ for $i \in \{1,2,3,4\}$ (FL, RL, FR, RR). At normalized global phase $\Phi(t) = (t / T) \bmod 1$, the local phase of leg $i$ is $\varphi_i = (\Phi + \phi_i) \bmod 1$:

* **Stance Phase** ($\varphi_i \in [0, \beta)$): Foot is in contact with the ground, supporting and propelling the body. Normalized stance progress is $u_{\text{st}} = \varphi_i / \beta \in [0, 1)$.
* **Swing Phase** ($\varphi_i \in [\beta, 1)$): Foot is lifted and advanced to the next foothold. Normalized swing progress is $u_{\text{sw}} = (\varphi_i - \beta) / (1 - \beta) \in [0, 1)$.

### 3.2 Crawl vs. Trot Gait Patterns

| Gait | Duty Factor ($\beta$) | Legs in Stance | Phase Offsets $[\phi_1, \phi_2, \phi_3, \phi_4]$ (FL, RL, FR, RR) | Stability Type |
| :--- | :---: | :--- | :---: | :--- |
| **Crawl** | $0.75$ | 3 legs (1 swings at a time; sequence: RR → FR → RL → FL) | $[0.00,\; 0.25,\; 0.50,\; 0.75]$ | Statically stable (CM stays inside support triangle) |
| **Trot** | $0.50$ | 2 diagonal legs (FL+RR / RL+FR) | $[0.00,\; 0.50,\; 0.50,\; 0.00]$ | Dynamically stable (rapid diagonal alternation) |

### 3.3 Velocity-Driven Trajectory Generation (Twist $\to$ Foot Motion)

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

## 4. Static Equilibrium, Joint Torque Analysis, and Actuator Validation

### 4.1 Body–Leg Coupling and Principle of Virtual Work

Let $\mathcal{C} \subseteq \{1,2,3,4\}$ be the set of $k = |\mathcal{C}|$ legs currently in stance, with ground reaction forces $f_i \in \mathbb{R}^3$ (exerted by the ground on foot $i$, expressed in $\mathcal{F}_B$, subject to unilateral contact $f_{i,z} \ge 0$). Neglecting leg inertia during quasi-static motion, force and moment equilibrium about the CM (origin of $\mathcal{F}_B$) requires:

$$
\underbrace{\begin{bmatrix} I_3 & \cdots & I_3 \\ [p_{i_1}]_\times & \cdots & [p_{i_k}]_\times \end{bmatrix}}_{A(\mathcal{C}) \in \mathbb{R}^{6 \times 3k}} \begin{bmatrix} f_{i_1} \\ \vdots \\ f_{i_k} \end{bmatrix} = \begin{bmatrix} -M g \\ 0 \end{bmatrix}, \qquad g = \begin{bmatrix} 0 \\ 0 \\ -9.81 \end{bmatrix}\text{ m/s}^2
$$

where $[p_i]_\times$ is the $3\times 3$ skew-symmetric cross-product matrix of $p_i$ and $M$ is the total robot mass.

By the principle of virtual work ($\tau_i^T \delta q_i + f_i^T \delta p_i = 0$), the static joint torque vector $\tau_i = [\tau_{i,1},\; \tau_{i,2},\; \tau_{i,3}]^T$ required to sustain ground reaction force $f_i$ is:

$$
\tau_i = -J_i^T(q_i)\,f_i = -\left(J_i^{(0)}(q_i)\right)^T R_z(-\psi_i)\,f_i
$$

For a vertical ground reaction $f_{i,z}$ and horizontal propulsion/friction force $f_{i,t} = \mu f_{i,z}$ (evaluated at neutral coxa $q_{i,1} = 0$), the joint torque magnitudes simplify to:

$$
|\tau_{i,1}| = r_i |f_{i,t}|, \qquad |\tau_{i,2}| = d_i f_{i,z}, \qquad |\tau_{i,3}| = \left|L_3 \cos(q_{i,2} + q_{i,3})\right| f_{i,z}
$$

### 4.2 Numerical Torque and Gait Speed Evaluation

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

### 4.3 Engineering Justification: Hybrid 8× SG90 + 4× MG90S
* **Why SG90 for $J_{i,1}$ and $J_{i,3}$:** Across all gaits, $|\tau_{i,1}| \le 0.71\text{ kgf}\cdot\text{cm}$ and $|\tau_{i,3}| \le 0.54\text{ kgf}\cdot\text{cm}$, remaining within the SG90's safe continuous operating envelope ($\le 0.72\text{ kgf}\cdot\text{cm}$, or $\approx 45\%$ of stall). Retaining SG90 at the distal tibia joint keeps leg inertia and total cost low.
* **Why MG90S at 6 V for $J_{i,2}$:** The femur joint $J_{i,2}$ carries the full horizontal moment arm $d_i f_{i,z}$. Upgrading only the four $J_{i,2}$ actuators to metal-gear MG90S servos (powered at **6 V** via the dedicated XL4015 5 A buck regulator) raises stall torque from $1.6$ to $2.2\text{ kgf}\cdot\text{cm}$ ($+37.5\%$), cuts deadband in half ($10\text{ }\mu\text{s} \to 5\text{ }\mu\text{s}$), reduces gear backlash for sharper VIO/SLAM imagery, and prevents nylon gear stripping during Trot touchdown impacts—while adding only $\approx 18\text{ g}$ total mass located close to the body CM.
