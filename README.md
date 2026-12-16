# Closed-Loop Velocity & Disturbance Control for a Mobile Robot Drive

![MATLAB](https://img.shields.io/badge/MATLAB%20%2F%20Simulink-Model--Based%20Design-0076A8?style=flat-square&logo=mathworks&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17%20(Zero%20Dependencies)-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Control](https://img.shields.io/badge/Control-PIDF%20%7C%20LQI%20%7C%20Anti--Windup-2EA44F?style=flat-square)
![Loop Rate](https://img.shields.io/badge/Embedded%20Loop-100%20Hz%20(T_s%20%3D%2010%20ms)-6F42C1?style=flat-square)

An end-to-end **Model-Based Design (MBD)** control engineering study for a human-collaborative differential-drive mobile robot (**35 kg** chassis, **24 V** brushed DC traction motor, **20:1** gearbox, **0.10 m** wheel radius). The project spans coupled electromechanical plant modeling, classical and optimal controller synthesis, nonlinear disturbance & saturation verification, frequency-domain robustness analysis, Simulink validation, and **100 Hz C++17** real-time implementation.

---

## Engineering Workflow

```mermaid
flowchart LR
    A["1. Plant Modeling<br/>matlab/Robot_Plant.m"] --> B["2. Controller Synthesis<br/>matlab/Controller_Design.m"]
    B --> C["3. Nonlinear Verification<br/>matlab/Nonlinear_Sim.m"]
    B --> D["4. Simulink Validation<br/>simulink/MobileRobot_Simulink.slx"]
    B --> E["5. Stability & Discretization<br/>matlab/Stability_Analysis.m"]
    E --> F["6. Embedded Deployment<br/>cpp/robot_pid_controller.cpp"]
```

---

## Repository Structure

```text
.
├── .gitignore                        # Excludes MATLAB caches, C++ build artifacts & local clutter
├── README.md                         # Project documentation & engineering analysis
├── matlab/
│   ├── Run_all.m                     # Master pipeline script (Stages 1–5)
│   ├── Robot_Plant.m                 # 2nd-order electromechanical TF & state-space model
│   ├── Controller_Design.m           # ZN-PID, MATLAB pidtune (PIDF), and State-Space LQI
│   ├── Nonlinear_Sim.m               # 1 kHz closed-loop test (±24 V saturation, noise, payload step)
│   ├── Stability_Analysis.m          # Bode margins, Nyquist, Root Locus & 100 Hz Tustin c2d
│   └── Build_Simulink_Model.m        # Programmatic Simulink model builder & runner
├── simulink/
│   └── MobileRobot_Simulink.slx      # Clamped closed-loop Simulink model
├── cpp/
│   ├── CMakeLists.txt                # CMake build configuration (C++17)
│   └── robot_pid_controller.cpp      # 100 Hz DiscretePID class & closed-loop test harness
└── results/
    ├── 01_open_loop.png              # Open-loop 1 V step response & pole-zero map
    ├── 02_controller_comparison.png  # Closed-loop step tracking: ZN-PID vs. PIDF vs. LQI
    ├── 03_nonlinear_disturbance.png  # Tracking & motor voltage under noise + 0.9 N·m handover
    ├── 04_bode_margins.png           # Bode diagram with Gain/Phase Margin annotations
    ├── 05_nyquist_root_locus.png     # Nyquist stability contour & open-loop Root Locus
    ├── 06_simulink_diagram.png       # Simulink closed-loop block diagram
    └── 07_simulink_scope.png         # Simulink Velocity_Scope step tracking waveform
```

---

## 1. Electromechanical Plant Modeling & Open-Loop Dynamics

**Script:** [`matlab/Robot_Plant.m`](matlab/Robot_Plant.m)

The traction axis is modeled as a coupled **2nd-order electromechanical system** combining armature electrical dynamics ($R_a, L_a$) with reflected wheel/chassis rotational mechanics ($J_{\text{eq}}, b_{\text{eq}}$) and back-EMF coupling ($K_t, K_e$).

### Physical Drivetrain Parameters

| Symbol | Parameter | Value | Units |
| :--- | :--- | :---: | :--- |
| $R_a$ | Armature resistance | `1.2` | $\Omega$ |
| $L_a$ | Armature inductance | `0.005` | $\text{H}$ |
| $K_t$ | Effective motor torque constant | `0.35` | $\text{N}\cdot\text{m/A}$ |
| $K_e$ | Back-EMF constant | `0.35` | $\text{V}\cdot\text{s/rad}$ |
| $J_{\text{eq}}$ | Equivalent wheel + reflected robot inertia | `0.045` | $\text{kg}\cdot\text{m}^2$ |
| $b_{\text{eq}}$ | Equivalent viscous friction coefficient | `0.08` | $\text{N}\cdot\text{m}\cdot\text{s/rad}$ |
| $r_w$ | Wheel radius | `0.10` | $\text{m}$ |

### Mathematical Model

Choosing the state vector $x = [i_a,\ \omega]^T$, control voltage input $u = V_a$, external payload torque disturbance $d = \tau_{\text{load}}$, and linear wheel velocity output $v = r_w \omega$:

$$
\dot{x} = \begin{bmatrix} -\frac{R_a}{L_a} & -\frac{K_e}{L_a} \\ \frac{K_t}{J_{\text{eq}}} & -\frac{b_{\text{eq}}}{J_{\text{eq}}} \end{bmatrix} x + \begin{bmatrix} \frac{1}{L_a} \\ 0 \end{bmatrix} V_a + \begin{bmatrix} 0 \\ -\frac{1}{J_{\text{eq}}} \end{bmatrix} \tau_{\text{load}}, \qquad v = \begin{bmatrix} 0 & r_w \end{bmatrix} x
$$

The open-loop voltage-to-velocity transfer function is:

$$
G(s) = \frac{v(s)}{V_a(s)} = \frac{r_w K_t}{(L_a s + R_a)(J_{\text{eq}} s + b_{\text{eq}}) + K_t K_e} = \frac{0.035}{0.000225\,s^2 + 0.0544\,s + 0.2185}
$$

### Open-Loop Insights

* **Timescale Separation (58× Pole Ratio):** The plant has two negative real poles at **$s = -237.69\text{ rad/s}$** (fast electrical RL pole) and **$s = -4.09\text{ rad/s}$** (slow mechanical inertia-friction pole). Armature current settles almost instantaneously while chassis inertia governs visible acceleration.
* **Why Open-Loop Control Fails:** For a unit $1\text{ V}$ step, the plant yields a DC gain of **$0.1602\text{ (m/s)/V}$** (capping no-load top speed at **$3.84\text{ m/s}$** at $24\text{ V}$), rise time of **$0.5378\text{ s}$**, and settling time of **$0.9618\text{ s}$**. Without feedback, a unit command suffers an **84.0% steady-state error**, and any ramp gradient, rolling friction shift, or added payload permanently slows the robot.

<p align="center">
  <img src="results/01_open_loop.png" alt="Open-Loop Step Response and Pole-Zero Map" width="85%">
</p>

---

## 2. Closed-Loop Controller Synthesis & Trade-Offs

**Script:** [`matlab/Controller_Design.m`](matlab/Controller_Design.m)

Three feedback architectures are synthesized and benchmarked against a $1.0\text{ m/s}$ step reference:

| Architecture | Formulation & Parameters | Steady-State Error | Engineering Trade-Off |
| :--- | :--- | :---: | :--- |
| **Open-Loop Plant** | Direct $V_a$ input, no velocity feedback | **84.0%** | Fails under unmodeled load torque or parameter drift |
| **Ziegler-Nichols PID (`C_zn`)** | Reaction-curve heuristic tuning ($T_f = 0.005\text{ s}$) | **0.0%** | Ultra-fast initial rise, but aggressive with large overshoot (~63%) and high control demand |
| **Filtered PID (`C_opt`)** | `pidtune(G_tf, 'PIDF')` targeting $65^\circ$ PM ($K_p = 8.6191,\ K_i = 66.3329,\ K_d = -0.0621,\ N = 7.1892$) | **0.0%** | Well-damped tracking (~7.5% overshoot), smooth actuator demand, strong high-frequency noise roll-off |
| **State-Space LQI (`K_lqi`)** | Augmented state $z = [i_a,\ \omega,\ \int(v - v_{\text{ref}})\,dt]^T$, $Q = \operatorname{diag}(0.1, 1.0, 280),\ R = 0.05$ ($K = [0.7394,\ 4.1305,\ 74.8331]$) | **0.0%** | Zero-overshoot monotonic response explicitly balancing velocity error against control effort |

### Key Control Design Decisions

* **Mandatory Integral Action:** An integrator forces steady-state tracking error to **0.0%** even in the presence of persistent opposing torques (payload mass, inclines, or viscous drag).
* **Derivative Low-Pass Filtering (`PIDF`):** Ideal differentiation amplifies high-frequency encoder jitter unboundedly. Adding a first-order filter ($1 / (T_f s + 1)$) preserves loop-shaping phase characteristics near crossover while rolling off high-frequency sensor noise.
* **Classical vs. Optimal Control:** Comparing `PIDF` (output feedback) against `LQI` (full-state feedback with integral error augmentation) contrasts frequency-domain margin shaping against quadratic optimal effort-vs-error weighting.

<p align="center">
  <img src="results/02_controller_comparison.png" alt="Closed-Loop Step Response Comparison" width="80%">
</p>

---

## 3. Nonlinear Realism, Saturation & Payload Disturbance Rejection

**Script:** [`matlab/Nonlinear_Sim.m`](matlab/Nonlinear_Sim.m)

Linear step responses hide the nonlinear limits that break physical drivetrains. Both **Optimized PIDF** and **State-Space LQI** are evaluated in a **$1\text{ kHz}$ ($\Delta t = 0.001\text{ s}$)** nonlinear time-domain loop over $t \in [0, 5.5]\text{ s}$ incorporating four physical constraints:

1. **Actuator Voltage Saturation ($\pm 24\text{ V}$):** Hard-clips motor terminal voltage to the 24 V battery rail.
2. **Conditional-Integration Anti-Windup (Clamping):** Freezes integrator accumulation whenever the actuator is saturated and the error pushes further into saturation, preventing overshoot and sluggish un-winding.
3. **Encoder Measurement Noise:** Injects reproducible Gaussian noise ($\sigma = 0.004\text{ m/s}$, `rng(42)`) directly into velocity feedback to verify derivative filter immunity and smooth voltage commands.
4. **Sudden Payload Handover ($+0.9\text{ N}\cdot\text{m}$ at $t = 2.5\text{ s}$):** After stepping to $1.0\text{ m/s}$ at $t = 0.2\text{ s}$, a sudden $0.9\text{ N}\cdot\text{m}$ opposing load torque step is applied at **$t = 2.5\text{ s}$** (simulating a human worker placing payload onto the moving robot), followed by a deceleration step to $0.5\text{ m/s}$ at $t = 4.0\text{ s}$.

Both controllers detect the sudden velocity dip at $t = 2.5\text{ s}$, automatically ramp armature voltage from ~6.2 V to ~9.3 V to supply the counter-torque within the $\pm 24\text{ V}$ budget, and restore exact target tracking without windup or instability.

<p align="center">
  <img src="results/03_nonlinear_disturbance.png" alt="Nonlinear Tracking Under Encoder Noise and Payload Handover" width="82%">
</p>

---

## 4. Stability Robustness & 100 Hz Real-Time Discretization

**Script:** [`matlab/Stability_Analysis.m`](matlab/Stability_Analysis.m)

Robustness against unmodeled drivetrain compliance, payload mass shifts, and sampling delays is quantified in the frequency domain prior to digital deployment:

* **Bode Stability Margins (`C_opt * G_tf`):**
  * **Gain Margin:** **$\infty\text{ dB}$** (phase stays strictly above $-180^\circ$ across all finite frequencies)
  * **Phase Margin:** **$69.5^\circ$** at gain crossover frequency **$\omega_{cp} = 7.19\text{ rad/s}$** — exceeding typical $45^\circ\text{–}60^\circ$ industrial motion-control targets and providing substantial delay tolerance.
* **Nyquist & Root Locus Validation:** The Nyquist diagram confirms zero encirclements of $-1 + j0$ for both designs, while the Root Locus of $G(s)$ demonstrates that the two open-loop real poles coalesce at $\sigma = -120.89\text{ rad/s}$ and remain strictly inside the left half-plane for all positive gains.
* **100 Hz Tustin Discretization:** Using `c2d(C_opt, 0.01, 'tustin')`, the controller is discretized at **$f_s = 100\text{ Hz}$** ($T_s = 0.01\text{ s}$), placing the Nyquist frequency at $\omega_N = \pi / T_s \approx 314.16\text{ rad/s}$ (**~43.7×** above the $7.19\text{ rad/s}$ crossover frequency). Tustin's bilinear transform preserves continuous-time stability by mapping the open left-half $s$-plane strictly inside the unit circle $|z| < 1$:

$$
s \approx \frac{2}{T_s}\frac{z - 1}{z + 1}
$$

<p align="center">
  <img src="results/04_bode_margins.png" alt="Bode Stability Margins" width="49%">
  <img src="results/05_nyquist_root_locus.png" alt="Nyquist Diagram and Root Locus" width="49%">
</p>

---

## 5. Simulink Closed-Loop Verification

**Files:** [`simulink/MobileRobot_Simulink.slx`](simulink/MobileRobot_Simulink.slx) · [`matlab/Build_Simulink_Model.m`](matlab/Build_Simulink_Model.m)

The tuned `PIDF` controller is programmatically assembled and simulated in Simulink with hardware saturation ($\pm 24\text{ V}$) and built-in **anti-windup clamping** enabled on the `Optimized_PID` block against the continuous `DC_Motor_Drive` plant, confirming clean $0.2\text{ s} \to 1.0\text{ m/s}$ step tracking in `Velocity_Scope`.

<p align="center">
  <img src="results/06_simulink_diagram.png" alt="Simulink Block Diagram" width="56%">
  <img src="results/07_simulink_scope.png" alt="Simulink Velocity Scope" width="41%">
</p>

---

## 6. Embedded 100 Hz C++17 Implementation

**Files:** [`cpp/robot_pid_controller.cpp`](cpp/robot_pid_controller.cpp) · [`cpp/CMakeLists.txt`](cpp/CMakeLists.txt)

[`cpp/robot_pid_controller.cpp`](cpp/robot_pid_controller.cpp) provides a standalone, zero-dependency **`DiscretePID`** C++17 class engineered for **$100\text{ Hz}$ ($T_s = 0.01\text{ s}$)** embedded execution:

* First-order low-pass filtered derivative ($\alpha = T_s / (T_f + T_s)$)
* Hardware output clamping to $[-24\text{ V}, +24\text{ V}]$ via `std::clamp`
* Conditional-integration anti-windup (`!is_saturated || (err * u_unsat < 0.0)`)
* Built-in closed-loop verification harness integrating the physical DC drive equations with $1\text{ ms}$ sub-steps ($t \in [0, 4.0]\text{ s}$, $1.0\text{ m/s}$ step at $t = 0.2\text{ s}$, $+0.9\text{ N}\cdot\text{m}$ payload handover at $t = 2.5\text{ s}$). *(The `main()` harness includes starter gains `Kp=18.5, Ki=95.0, Kd=0.45, Tf=0.005` with an inline marker showing where to substitute MATLAB's `C_opt` gains directly.)*

### Sample C++17 Closed-Loop Console Output

```text
Time(s)	Target(m/s)	Speed(m/s)	Voltage(V)
0.0000	0.0000		0.0000		0.0000
0.5000	1.0000		1.0034		6.9866
1.0000	1.0000		1.0072		6.2163
1.5000	1.0000		0.9999		6.2416
2.0000	1.0000		1.0000		6.2429
2.5000	1.0000		1.0000		6.2429
3.0000	1.0000		0.9789		9.4056
3.5000	1.0000		1.0002		9.3324
4.0000	1.0000		1.0000		9.3284
```

---

## Getting Started

### Prerequisites

* **MATLAB & Simulink** (with Control System Toolbox) to run the MBD scripts and `.slx` model
* **C++17 compiler** (`clang++`, `g++`, or `MSVC`) and optionally **CMake ≥ 3.14** for the embedded controller

### 1. Run the MATLAB & Simulink Pipeline

Set MATLAB's **Current Folder** to `matlab/` (so intermediate `.mat` workspace files resolve locally), then run:

```matlab
Run_all               % Executes Plant, Controller Design, Nonlinear Sim, and Stability Analysis
Build_Simulink_Model  % Optionally rebuilds and simulates MobileRobot_Simulink.slx
```

Or open [`simulink/MobileRobot_Simulink.slx`](simulink/MobileRobot_Simulink.slx) directly in Simulink.

### 2. Build & Run the C++17 Controller

**Option A — CMake:**

```bash
cmake -S cpp -B cpp/build
cmake --build cpp/build
./cpp/build/robot_pid_controller
```

**Option B — Direct compiler invocation (macOS / Linux):**

```bash
clang++ -std=c++17 -O2 cpp/robot_pid_controller.cpp -o cpp/robot_pid_controller
./cpp/robot_pid_controller
```
