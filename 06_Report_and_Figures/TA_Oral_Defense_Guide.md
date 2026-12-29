# Furuta Pendulum — TA Oral Defense & Technical Walkthrough Cheat-Sheet
**Courses:** MCT411 (Hybrid Control) / MCT413s (Control Systems Design 2) / MCT414 (Modern Control) — Fall 2026  
**Team:** Roger Yasser (2200488), Fady Ramy Adel (2200811), Bola Sameh Dawood (2200492), Mohamed Haitham Mohamed (2200738)

---

## 1. High-Level System Architecture (Walk the TA Through `furuta_hw_final.slx` Left → Right)

Explain the system as **5 clean functional sectors**:

### Sector 1: `01_Plant_Hardware_Arduino` (Physical Plant, Encoders, Velocity Estimator, Deadzone & Safety Driver)
* **What it does:** Bridges Simulink (running at `Ts = 0.01 s` = `100 Hz` via External Mode XCP on Arduino Mega 2560) to the real hardware.
* **Encoders & Resolution:**
  * **Arm (`θ0`):** Motor quadrature encoder on external interrupt pins `D2/D3`, `1920 CPR` (`2*pi/1920` rad/count ≈ `0.1875°/count`).
  * **Pendulum (`θ1`):** Optical quadrature encoder `YT06-OP-600B-5-24V` on `D18/D19` (with `INPUT_PULLUP` for its open-collector outputs). `600 PPR × 4 (quadrature 4x decoding) = 2400 CPR` (`0.15°/count`), exceeding the rubric's `≥360 PPR` requirement by a wide margin.
  * **Why `+ pi` offset (`th1_offset`)?** At power-on, the pendulum hangs straight down (`counts = 0`). Our linearized model defines **`θ1 = 0` as UPRIGHT** and **`θ1 = ±π` as HANGING DOWN**. Adding `π` maps hanging rest to `π` and upright to `0` (modulo `2π`).
* **Velocity Estimator (`hw_vel_estimator`):**
  * **Why NOT raw derivative `(th - th_prev)/Ts`?** Encoder quantization (`0.15°` steps) divided by `Ts = 0.01 s` creates massive velocity spikes (`±26 rad/s` noise!).
  * **Our solution:** Discrete first-order low-pass filtered differentiator with **`tau = 0.02 s`** (`beta = Ts / (tau + Ts) = 1/3`):
    `w_f[k] = (1 - beta)*w_f[k-1] + beta*(th[k] - th[k-1])/Ts`
  * **Trade-off to mention to the TA:** Smaller `tau` (< 0.01 s) passes quantization noise into `Kd*w1` causing motor buzz; larger `tau` (> 0.04 s) adds phase lag that destabilizes the upright pole (`+11.81 rad/s`). `tau = 0.02 s` is the clean sweet spot.
* **Deadzone Compensation & Voltage Clamp (`safety_and_dz`):**
  * Formula: `V_comp = V_cmd + (0.6 * V_dz) * tanh(V_cmd / 0.4)`, clamped to **`V_max = ±8.0 V`**.
  * **Why `V_dz = 1.5 V`?** Measured experimentally during our unloaded motor step test — the L298N bipolar H-bridge drops ~1.4–2.0 V across its BJTs plus gearbox static friction (stiction).
  * **Why `0.6 * V_dz` with smooth `tanh(V_cmd / 0.4)` instead of `1.0 * V_dz * sign(V_cmd)`?** Full `100%` discontinuous `sign()` overcompensates around `0 V` and causes violent chattering/limit cycles. Smooth `60%` `tanh` compensation lifts the motor out of deadband cleanly without buzzing.
  * **Why clamp at `±8.0 V` on a `12 V` supply?** Protects the L298N and power supply from current spikes during capture/disturbances, avoids violent mechanical kicks, and keeps the motor inside its linear speed/torque region.
* **PWM Driver (`voltage_to_l298n`):** Converts `V_out ∈ [-12, +12]` to 8-bit `PWM ∈ [0..255]` (`ENA` Pin 9) and direction pins `IN1/IN2` with a `±0.05 V` deadband to avoid H-bridge flicker near zero.

---

### Sector 2: `02_Sensor_&_Estimator.` (Angle Wrapping & State Vector Assembly)
* **What it does:** Wraps `θ1` into `[-π, +π]` using **`th1_wrap = atan2(sin(th1), cos(th1))`**, computes `cos(th1)`, and packs the 4-element state vector **`x_state = [θ0, θ1_wrap, ω0, ω1]^T`**.
* **Why wrap `θ1` using `atan2(sin, cos)`?** If the pendulum spins 3 full turns during swing-up, raw `θ1` reaches `6π` (`18.85 rad`), even though physically it is upright (`0 rad`). Wrapping guarantees upright is ALWAYS `0 rad` regardless of how many rotations happened!
* **Why do we NOT wrap `θ0`?** Because `θ0` is the rotary arm angle connected to physical wires — we MUST track its true total rotation so `SAFE_STOP` triggers at `|θ0| > 2.5 rad` (`±143°`) before cables ever twist or snap!

---

### Sector 3: `03_Controllers_Bank` (LQR, Pole Placement, Dual-Loop PD/PID)
All three controllers implement the exact unified full-state feedback law **`u = -K * x_state`** on the **verified hardware linearized plant**:
* **`A_hw`** (upright `θ1 = 0`):
  * Open-loop poles: **`0` (arm integrator), `+11.81 rad/s` (unstable upright pole), `-12.38 rad/s` (stable pendulum pole), `-16.85 rad/s` (geared motor damping pole)**.
  * Controllability rank = **`4/4`**, Observability rank = **`4/4`**.
* **`B_hw = [0; 0; +24.4505; -29.9480]`**
  * **Great TA talking point (Simscape vs. Hardware sign reconciliation):** In Simscape CAD, `joint_pendulum` had the opposite `θ1` axis (`B_sim(4) = +29.95`, `k_e = -8`), whereas on the physical rig `+V` drives `+θ0` and positive swing-up gain `k_e = +3.5` proved `B_hw(4) = -29.95`. Aligning all three controllers directly with `(A_hw, B_hw)` made all 4 gains negative (`K = [-k1, -k2, -k3, -k4]`), meaning `u = +|k1|θ0 + |k2|θ1 + |k3|ω0 + |k4|ω1`. (Notice the **positive** sign on `θ0` — because an inverted pendulum is **non-minimum phase**: to move the arm back to `0`, the arm first moves slightly *away* to lean the pendulum toward `0`, then chases underneath it!)

#### Controller 1: LQR (Optimal Control — Best Hardware Performer)
* **Cost Function:** `J = ∫ (x^T Q x + u^T R u) dt` solved via the Continuous Algebraic Riccati Equation (`lqr(A_hw, B_hw, Q, R)`).
* **Phase 2 Simulation Parameters (`±12 V`):** `Q = diag([10, 400, 1, 20])`, `R = 1` → `K_lqr = [-3.16, -66.18, -2.85, -6.76]`.
* **Hardware Parameters (`±8 V`, `100 Hz`):** **`Q = diag([100, 400, 2, 15])`, `R = 150`** → **`K_lqr_hw = [-0.8165, -26.7294, -1.5624, -2.1522]`**.
* **Why these exact `Q` and `R` values (Bryson's Rule)?**
  * `Q_th1 = 400` strongly penalizes pendulum tilt (tight upright stability).
  * `Q_w1 = 15` damps pendulum velocity without amplifying encoder noise.
  * `Q_th0 = 100` keeps `|K(1)| = sqrt(Q_th0 / R) = sqrt(100/150) = 0.82`, firmly centering the arm away from `±2.5 rad` without fighting the pendulum.
  * `R = 150` penalizes voltage effort so capture peaks stay inside the linear `±8 V` clamp (whereas `R = 1` commanded `>40 V`, causing violent saturation!).
* **Why LQR works best on real hardware:** LQR mathematically guarantees **≥60° phase margin** and **infinite upper gain margin** (Kalman inequality), making it naturally tolerant of our `~25 ms` sampling + LPF lag and L298N deadzone!

#### Controller 2: Pole Placement (Full-State Feedback)
* **Method:** `place(A_hw, B_hw, p_des)` places all 4 closed-loop eigenvalues of `(A_hw - B_hw*K_pp)` explicitly in the Left Half-Plane.
* **Phase 2 Simulation Poles:** `p_des = [-14, -18, -8 ± 6j]` (`ζ = 0.80`, `ωn = 10 rad/s`, `Ts ≈ 0.5 s`) → `K_pp = [-6.98, -40.72, -2.72, -3.24]`.
* **Hardware Poles:** **`p_des_hw = [-20, -15, -6.5, -1.6]`** → **`K_pp_hw = [-0.8645, -25.9610, -1.4609, -2.0504]`**.
* **Why these poles?** Overdamped real poles (`ζ = 1.0`, zero oscillatory overshoot), keeping the fast poles near the motor's natural `-16.85 rad/s` pole (avoiding unnecessary voltage saturation) while placing the slow arm-centering pole at `-1.6 rad/s` so `K_pp(1) = -0.86` stays gentle on `θ0`.

#### Controller 3: Dual-Loop PD/PID
* **Why Dual-Loop (4 gains) instead of single-loop PID on `θ1` alone?** Because `A_up` has an open-loop pole at `s = 0` (`θ0` integrator), stabilizing `θ1` alone leaves the arm drifting continuously until hitting `±2.5 rad` `SAFE_STOP`. We combine an inner upright PD loop (`Kp1, Kd1`) with an outer arm-centering PD loop (`Kp0, Kd0`).
* **Why `Ki1 = 0` (no integral term on `θ1`)?** An integrator adds `-90°` phase lag at low frequencies, shrinking the conditionally stable inverted pendulum's phase margin and causing slow limit cycles / windup under L298N deadzone.
* **Phase 2 Simulation Gains:** `Kp1 = 40, Kd1 = 3.2, Kp0 = 6, Kd0 = 2.5` → **Gain Margin = `-7.78 dB` (lower margin at `6.1 rad/s`), Phase Margin = `68.1°` (at `31 rad/s`)**.
* **Hardware Gains:** **`Kp0 = -0.75, Kp1 = -27.5, Kd0 = -1.55, Kd1 = -2.20`**.

---

### Sector 4: `05_Hybrid_Supervisor` (MATLAB Stateflow Supervisory Controller — **Core MCT411 Topic!**)
* **What is a Hybrid Control System?** It couples **discrete-event supervisory states** (`SWING_UP`, `STABILIZE`, `SAFE_STOP`) with **continuous/discrete-time control laws** executing inside each state. You CANNOT use a single linear controller globally because `cos(θ1)` flips sign between bottom (`-1`) and top (`+1`), so nonlinear swing-up and linear stabilization must be switched cleanly.
* **The 3 States & What Runs Inside Each:**
  1. **`SWING_UP` (`mode_id = 1`, Default State):**
     * Executes the **Åström–Furuta energy-based swing-up law directly inside the state**:
       `E = 0.5*J1_eff*w1^2 + m1*g*l1*(cos(th1_wrap) - 1)` (where `E = 0` at upright, `E = -2*m1*g*l1` at bottom).
       `u_swing = sat_{±3.5V}( k_e * tanh(5*(E/E_scale - 0.12)) * tanh(5*w1*cos(th1_wrap)) - 0.5*th0 )`
     * **Why every piece exists:**
       * `tanh(...)` instead of `sign(...)`: smooth transition near `E = 0` and `w1 = 0` prevents chatter/limit cycles.
       * `gamma = 0.12` (energy overshoot): compensates joint friction and motor lag so the pendulum has just enough energy to crest upright slowly.
       * `k_e = +3.5`, `u_max = 3.5 V`: gentle pumping that builds swing amplitude over 2–3 cycles without slamming the arm.
       * `-0.5 * th0`: gentle centering spring that prevents the arm from walking into `SAFE_STOP` during swing-up.
       * Startup kick (`+3.0 V` when `|w1| < 0.30 && |th1_wrap| > 2.6`): overcomes the `w1 = 0` equilibrium so swing-up self-starts autonomously when `SWING_ENABLE = 1`.
  2. **`STABILIZE` (`mode_id = 2`):**
     * Applies `u_out = u_stab` immediately on `entry:` and `during:` (routing whichever controller — LQR, PP, or PID — is selected by `CTRL_SELECT`).
  3. **`SAFE_STOP` (`mode_id = 3`):**
     * Forces `u_out = 0 V` immediately on `entry:` and `during:` to protect mechanical hardware and wiring.
* **Every Transition Guard & Why That Exact Number Was Chosen:**
  1. **Priority 1 Safety Guard (`SWING_UP → SAFE_STOP` & `STABILIZE → SAFE_STOP`):**
     `[abs(th0) > 2.5 || e_stop > 0.5]`
     * **Why Priority 1?** Safety ALWAYS overrides control logic.
     * **Why `2.5 rad` (`±143°`)?** Gives generous swing room (`286°` total arc) while stopping well short of twisting/tearing the pendulum encoder cable.
     * **`e_stop > 0.5`:** Instant software emergency stop triggered from the red Dashboard button.
  2. **Priority 2 Capture Guard (`SWING_UP → STABILIZE`):**
     `[abs(th1_wrap) < 0.28 && abs(w1) < 6.5 && e_stop < 0.5]`
     * **Why `|θ1| < 0.28 rad` (`±16°`)?** Inside `±16°`, `sin(θ1) ≈ θ1` within `1.3%` and `cos(θ1) > 0.96`, so our linearized model `(A_hw, B_hw)` is accurate and `u_stab` stays within `±8 V`.
     * **Why `|w1| < 6.5 rad/s`?** If the pendulum enters the top zone moving too fast (e.g., `15 rad/s`), `K(4)*w1` alone saturates the `±8 V` clamp and fails to brake it! Checking BOTH angle AND angular rate ensures low-energy smooth handover.
  3. **Priority 2 Fallback Guard (`STABILIZE → SWING_UP`):**
     `[abs(th1_wrap) > 0.50]`
     * **Why `0.50 rad` (`±28.6°`) instead of `0.28 rad`?** **HYSTERESIS!** If entry and exit thresholds were identical (`0.28 rad`), noise or a disturbance near `16°` would cause rapid chattering (Zeno-like switching) between `SWING_UP` and `STABILIZE`. The `0.22 rad` hysteresis band lets the stabilizing controller fight disturbances up to `28.6°` before safely falling back to `SWING_UP`.
  4. **Recovery Guard (`SAFE_STOP → SWING_UP`):**
     `[reset_safe > 0.5 && e_stop < 0.5 && abs(th0) < 2.2]`
     * Requires the operator to recenter the arm inside `±2.2 rad` (`±126°`, hysteresis below `2.5 rad`), clear `E-STOP`, and click **`Reset Safe-Stop`** — preventing accidental re-engagement while twisted.

---

### Sector 5: Unified Real-Time Dashboard & Embedded 3D Digital Twin (`FurutaDashboardApp.m`)
* **How it synchronizes in real time (No lag, No XCP crashes):**
  * The 6 real scalar signals (`dash_th0..dash_mode`) are marked with `TestPoint = on` and `Simulink.sdi.markSignalForStreaming(..., 'on')` so the Arduino Mega streams them live over XCP into `Simulink.sdi`.
  * The Dashboard polls `Simulink.sdi` on a non-blocking **10 Hz `fixedSpacing` timer** (leaving >90% CPU free for Simulink XCP) and updates the embedded 3D forward kinematics (`P1`, `P2`), rolling plots (`θ1, θ0, u`), and hybrid state badge inside one unified window.
  * Live UI buttons (`LQR / PP / PID`, `Swing-Up ON`, `E-STOP`, `Reset Safe-Stop`) update top-level Constant blocks and call `set_param(mdl, 'SimulationCommand', 'update')` to push parameter packets live over XCP to the Arduino Mega.

---

## 2. Top 6 Tough TA Questions & Winning Answers

1. **TA: "Why did you get a NEGATIVE Gain Margin (`-7.78 dB`) for your PID controller? Isn't a negative Gain Margin unstable?"**
   * **Answer:** "Great question — no! Because the inverted pendulum is **open-loop unstable** (one RHP pole at `+11.81 rad/s`), by the Nyquist criterion the closed-loop system is **conditionally stable**: it requires at least one counterclockwise encirclement of `-1`. A gain margin of `-7.78 dB` (`0.41`) is a **lower gain margin**, meaning the system stays stable for *all higher gains* and only loses stability if the loop gain drops below 41% of nominal!"
2. **TA: "Why did `LQR` stabilize best on the real hardware compared to aggressive Phase 2 `PP`/`PID`?"**
   * **Answer:** "Three physical effects: (1) our Arduino HIL runs at `100 Hz` (`Ts = 0.01 s`) with a `20 ms` velocity filter, adding `~25 ms` of phase lag; (2) the L298N + gearbox introduces `~1.5 V` deadzone and backlash; and (3) hardware voltage is clamped at `±8 V`. LQR mathematically guarantees at least `60°` phase margin and explicitly penalizes control effort (`R = 150`), keeping voltage inside the linear `±8 V` region without saturating."
3. **TA: "How did you verify your physical model parameters are accurate?"**
   * **Answer:** "Two independent validations: (1) Phase 1 open-loop Simscape Multibody vs. analytical Euler–Lagrange ODE matched to `1.2×10⁻⁴ rad` RMS error on `θ1`; (2) our two-step loaded vs. unloaded motor step test separated `J_m, b_eff, K_v` using CAD-measured `J0`, and an independent free-spin frequency check on hardware measured `ω_n = 12.21 rad/s` vs. our model's `12.15 rad/s` (<0.5% error)."
4. **TA: "Why is `K(1)` (the arm angle gain `θ0`) the SAME sign as `K(2)` (pendulum angle `θ1`)?"**
   * **Answer:** "Because the inverted pendulum is **non-minimum phase**. If the arm is at `+θ0` and wants to return to `0`, moving the arm directly toward `0` would make the pendulum fall outward toward `+θ1`. Instead, the controller first nudges the arm slightly *away* from `0` to lean the pendulum inward toward `0`, and then chases underneath it back to the origin."
5. **TA: "Why is `SWING_UP` implemented inside Stateflow instead of just running `LQR` from the bottom?"**
   * **Answer:** "LQR is designed on the linearization around `θ1 = 0` (`cos(0) = +1`). At the bottom (`θ1 = π`), `cos(π) = -1` reverses the inertial coupling sign, so the linear upright controller cannot swing the pendulum up. Stateflow manages the discrete hybrid transition between the nonlinear energy-pumping law (executing inside `SWING_UP`) and linear stabilization (`STABILIZE`), with hysteresis (`0.28` vs `0.50 rad`) and safety fallback (`SAFE_STOP`)."
6. **TA: "How do you guarantee the 3D Digital Twin is truly synchronized with hardware and not just an offline simulation?"**
   * **Answer:** "During HIL operation, `FurutaDashboardApp` disables Simscape completely and reads the exact live encoder angles `dash_th0` and `dash_th1`, actuator voltage `dash_u`, and Stateflow `dash_mode` streamed directly from the Arduino Mega over XCP (`Simulink.sdi`). If you move the real pendulum by hand with 12 V power off, the 3D Digital Twin moves in exact lockstep."
