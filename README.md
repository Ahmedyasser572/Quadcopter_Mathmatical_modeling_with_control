# Quadrotor UAV 6-DOF Modeling & Cascaded PID Control — Technical Documentation

> **Platform:** MATLAB / Simulink R2024b (v24.2)  
> **Primary Model:** `UAV_Plant_Model.slx`  
> **Initialization Script:** `UAV_parameters.m`

---

## 1. Project Overview & File Inventory

This repository implements a **6-DOF nonlinear quadrotor UAV plant** coupled with a **cascaded 6-channel PID trajectory-tracking controller** in Simulink. The model is derived from Newton–Euler rigid-body dynamics for a Plus (`+`) quadrotor configuration and tracks a 3D ascending helical reference path with a time-varying yaw profile.

### Repository Contents

| File / Folder | Type | Purpose |
| :--- | :--- | :--- |
| `UAV_Plant_Model.slx` | Simulink Model | Closed-loop 6-DOF quadrotor plant + cascaded PID control system (R2024b). |
| `UAV_parameters.m` | MATLAB Script | Defines workspace parameters (`Ix`, `Iy`, `Iz`, `Ir`, `Ct`, `Cq`, `l`, `m`, `g`) required by `UAV_Plant_Model.slx`. |
| `untitled2.m` | MATLAB Script | Alternate quadrotor parameter set (different airframe, hover calculations, motor speed limits, 12-state initial vector; unused by `UAV_Plant_Model.slx`). |
| `4 - From Theory to a Working Simulink Model__10 - Drone-parameters.txt` | Reference Note | Course parameter snippet (identical numeric values to `UAV_parameters.m`, using `b`/`d` instead of `Ct`/`Cq`). |
| `4 - From Theory to a Working Simulink Model__10 - Omega.txt` | Reference Note | Reference MATLAB function for computing rotor angular speeds and residual speed $\Omega$. |
| `5 - Design the PID controler__14 - Desired-angles.txt` | Reference Note | Source code for the attitude inversion block (`MATLAB Function1`). |
| `5 - Design the PID controler__14 - Desired-trajectory.txt` | Reference Note | Source code for the helical reference trajectory block (`MATLAB Function`). |
| `6 - Review WrapUp__17 - Brian daugla Matlab Drone.txt` | Reference Note | Link to Brian Douglas's MATLAB/Simulink Drone Control YouTube playlist. |
| `UAV_Plant_Model.slxc`, `Plant_model.slxc`, `slprj/` | Build Cache | Auto-generated Simulink accelerator, JIT, and Stateflow/EML compilation artifacts (can be regenerated). |

---

## 2. System Architecture & Signal Flow

The control architecture splits the underactuated 6-DOF quadrotor (4 inputs: $T, \tau_\phi, \tau_\theta, \tau_\psi$; 6 outputs: $X, Y, Z, \phi, \theta, \psi$) into an **outer position/yaw loop** and an **inner attitude loop**:

1. **Reference Generator (`MATLAB Function`)** produces desired $(x_d, y_d, z_d, \psi_d)$ from simulation time $t$.
2. **Outer Position PIDs** compute virtual horizontal thrust components $(T_x, T_y)$ from $(x_d - X, y_d - Y)$ and total vertical thrust $T$ from $(z_d - Z)$.
3. **Attitude Inversion (`MATLAB Function1`)** maps $(T_x, T_y, T, \psi_d)$ into desired roll and pitch angles $(\phi_d, \theta_d)$, clamped to $\pm 30^\circ$ ($\pm\pi/6\text{ rad}$).
4. **Inner Attitude PIDs + Yaw PID** compute body torques $(\tau_\phi, \tau_\theta, \tau_\psi)$ from $(\phi_d - \phi, \theta_d - \theta, \psi_d - \psi)$.
5. **Plant Subsystems** integrate the **Rotational Equations** (including the `Motor_Mixer` gyroscopic residual speed) to obtain $(\phi, \theta, \psi)$, then drive the **Translational Equations** (`Trasitonal Equations`) with $(\phi, \theta, \psi)$ and global `Thrust_total` to obtain $(X, Y, Z)$.

### Closed-Loop Control & Plant Block Diagram

```mermaid
flowchart LR
    CLK["Clock (t)"] --> TRAJ["MATLAB Function - Desired Trajectory (xd, yd, zd, psid)"]

    TRAJ -->|xd| SUMX(("Sum: xd - X"))
    TRAJ -->|yd| SUMY(("Sum1: yd - Y"))
    TRAJ -->|zd| SUMZ(("Sum3: zd - Z"))
    TRAJ -->|psid| SUMPSI(("Sum2: psid - psi"))
    TRAJ -->|psid| INV

    SUMX --> PIDX["PID Controller1 (X Loop)"] -->|Tx| INV["MATLAB Function1 - Desired Angles (clamped +/- pi/6)"]
    SUMY --> PIDY["PID Controller2 (Y Loop)"] -->|Ty| INV
    SUMZ --> PIDZ["PID Controller (Z Loop)"] -->|T| INV
    PIDZ -->|T| ROT
    SUMPSI --> PIDPSI["PID Controller3 (Yaw Loop)"] -->|tau_psi| ROT

    INV -->|phid| SUMPHI(("Sum4: phid - phi"))
    INV -->|thetad| SUMTH(("Sum5: thetad - theta"))

    SUMPHI --> PIDPHI["PID Controller4 (Roll Loop)"] -->|tau_phi| ROT
    SUMTH --> PIDTH["PID Controller5 (Pitch Loop)"] -->|tau_theta| ROT

    subgraph PLANT["6-DOF Quadrotor Plant"]
        ROT["Rotational Equations + Motor_Mixer (+)"]
        TRANS["Trasitonal Equations (Translational Dynamics)"]
        ROT -->|"Phi, Theta, Psi"| TRANS
        ROT -.->|"Global Goto: Thrust_total"| TRANS
    end

    ROT -.->|"Goto: phi, theta, psi"| FB1["Attitude Feedback"]
    TRANS -.->|"Goto: X, Y, Z"| FB2["Position Feedback"]
    FB1 -.-> SUMPHI
    FB1 -.-> SUMTH
    FB1 -.-> SUMPSI
    FB2 -.-> SUMX
    FB2 -.-> SUMY
    FB2 -.-> SUMZ

    TRANS --> LOG["Scopes (X, Y, Z vs ref) & To Workspace"]
```

---

## 3. Mathematical Model

### 3.1 Coordinate Convention & State Variables

- **Inertial (Earth) frame position:** $\mathbf{p} = [X, Y, Z]^T$ with $+Z$ upward (gravity $-g$ along $Z$).
- **Euler angles (ZYX roll–pitch–yaw):** $\boldsymbol{\eta} = [\phi, \theta, \psi]^T$ (roll about $x$, pitch about $y$, yaw about $z$).
- **Control inputs:**
  - $T$ (`Thrust`): Total collective thrust force [N]
  - $\tau_\phi$ (`Roll moment`): Roll torque [N·m]
  - $\tau_\theta$ (`Pitch moment`): Pitch torque [N·m]
  - $\tau_\psi$ (`Yaw moment`): Yaw torque [N·m]

### 3.2 Translational Dynamics

Using the ZYX rotation matrix from body frame to inertial frame, the translational accelerations are:

$$
\ddot{X} = \frac{T}{m}\bigl(\cos\phi\sin\theta\cos\psi + \sin\phi\sin\psi\bigr)
$$

$$
\ddot{Y} = \frac{T}{m}\bigl(\cos\phi\sin\theta\sin\psi - \sin\phi\cos\psi\bigr)
$$

$$
\ddot{Z} = \frac{T}{m}\bigl(\cos\phi\cos\theta\bigr) - g
$$

These three equations are implemented directly in `Trasitonal Equations` (SID `59`) and double-integrated with zero initial conditions.

### 3.3 Rotational Dynamics

Under the small-angle approximation ($\dot{\phi} \approx p$, $\dot{\theta} \approx q$, $\dot{\psi} \approx r$), the theoretical Newton–Euler rotational equations with rotor gyroscopic precession are:

$$
\ddot{\phi} = \frac{I_y - I_z}{I_x}\dot{\theta}\dot{\psi} - \frac{I_r}{I_x}\dot{\theta}\Omega_{\text{res}} + \frac{\tau_\phi}{I_x}
$$

$$
\ddot{\theta} = \frac{I_z - I_x}{I_y}\dot{\phi}\dot{\psi} + \frac{I_r}{I_y}\dot{\phi}\Omega_{\text{res}} + \frac{\tau_\theta}{I_y}
$$

$$
\ddot{\psi} = \frac{I_x - I_y}{I_z}\dot{\phi}\dot{\theta} + \frac{\tau_\psi}{I_z}
$$

where $\Omega_{\text{res}} = \omega_1 - \omega_2 + \omega_3 - \omega_4$ is the net residual rotor angular speed.

> **Important:** The actual Simulink implementation in `Rotational Equations` (SID `40`) differs from the theoretical pitch and yaw inertia terms and includes an extra $\pi/180$ gain on $\Omega_{\text{res}}$. See [Section 6 (Known Issues & Modeling Notes)](#6-known-issues--modeling-notes) for the exact implemented equations and fixes.

### 3.4 Motor Mixing (`+` Configuration)

For a Plus (`+`) frame with motor numbering **1: Front (CCW)**, **2: Right (CW)**, **3: Rear (CCW)**, **4: Left (CW)** at arm length $l$, thrust factor $C_t$, and drag factor $C_q$:

$$
w_T = \frac{T}{C_t}, \qquad w_\phi = \frac{\tau_\phi}{l\,C_t}, \qquad w_\theta = \frac{\tau_\theta}{l\,C_t}, \qquad w_\psi = \frac{\tau_\psi}{C_q}
$$

$$
\begin{aligned}
\omega_1 &= \sqrt{\max\!\left(0,\;\frac{w_T + 2w_\theta + w_\psi}{4}\right)} \\
\omega_2 &= \sqrt{\max\!\left(0,\;\frac{w_T - 2w_\phi - w_\psi}{4}\right)} \\
\omega_3 &= \sqrt{\max\!\left(0,\;\frac{w_T - 2w_\theta + w_\psi}{4}\right)} \\
\omega_4 &= \sqrt{\max\!\left(0,\;\frac{w_T + 2w_\phi - w_\psi}{4}\right)}
\end{aligned}
$$

$$
\Omega_{\text{res}} = \omega_1 - \omega_2 + \omega_3 - \omega_4
$$

### 3.5 Attitude Inversion (Outer-to-Inner Mapping)

Using small-angle approximations ($\sin\phi \approx \phi$, $\sin\theta \approx \theta$, $\cos\theta \approx 1$) on the horizontal thrust projection:

$$
\phi_d = \operatorname{clip}\!\left(\frac{T_x \sin\psi_d - T_y \cos\psi_d}{T},\; -\frac{\pi}{6},\; \frac{\pi}{6}\right)
$$

$$
\theta_d = \operatorname{clip}\!\left(\frac{T_x \cos\psi_d + T_y \sin\psi_d}{T \cos\phi_d},\; -\frac{\pi}{6},\; \frac{\pi}{6}\right)
$$

*(Note: in `MATLAB Function1`, $\theta_d$ uses the unclipped $\phi_d$ before clamping both angles to $[-\pi/6, \pi/6]$.)*

### 3.6 Reference Trajectory

```matlab
function [xd, yd, zd, psid] = fcn(t)
    xd   = cos(0.2*t);   % Circular X path, period ~31.4 s, radius 1 m
    yd   = sin(0.2*t);   % Circular Y path, period ~31.4 s, radius 1 m
    zd   = 10*t;         % Constant climb rate of 10 m/s (500 m at t = 50 s)
    psid = sin(t);       % Sinusoidal yaw oscillation, amplitude 1 rad (~57.3 deg)
end
```

---

## 4. Block-by-Block Simulink Breakdown (`UAV_Plant_Model.slx`)

### 4.1 Solver Configuration

| Parameter | Value |
| :--- | :--- |
| Solver Type | Fixed-step |
| Solver | `ode4` (4th-order Runge–Kutta) |
| Fixed Step Size | `1e-5` s (100 kHz — 5,000,000 steps over 50 s) |
| Start Time | `0.0` s |
| Stop Time | `50` s |
| MATLAB / Simulink Version | R2024b (`24.2.0.2712019`) |

### 4.2 Top-Level Blocks (`system_root`)

#### Reference & Control Logic
| Block Name | SID | Type | Role / Wiring |
| :--- | :---: | :--- | :--- |
| `Clock` | `159` | Clock | Supplies simulation time `t` to `MATLAB Function`. |
| `MATLAB Function` | `158` | SubSystem (EML) | Generates `[xd, yd, zd, psid]` from `t`. |
| `MATLAB Function1` | `160` | SubSystem (EML) | Computes `[phid, thetad]` from `[Tx, Ty, T, psid]`. |

#### Summing Junctions (All `Inputs = |+-`)
| Block Name | SID | Positive Input (`+`) | Negative Input (`-`) | Output Drives |
| :--- | :---: | :--- | :--- | :--- |
| `Sum` | `137` | `xd` (`158#out:1`) | `X` (`From` SID `149`) | `PID Controller1` ($e_x$) |
| `Sum1` | `138` | `yd` (`158#out:2`) | `Y` (`From1` SID `155`) | `PID Controller2` ($e_y$) |
| `Sum2` | `139` | `psid` (`158#out:4`) | `psi` (`From2` SID `146`) | `PID Controller3` ($e_\psi$) |
| `Sum3` | `156` | `zd` (`158#out:3`) | `Z` (`From3` SID `157`) | `PID Controller` ($e_z$) |
| `Sum4` | `163` | `phid` (`160#out:1`) | `phi` (`From4` SID `165`) | `PID Controller4` ($e_\phi$) |
| `Sum5` | `164` | `thetad` (`160#out:2`) | `theta` (`From5` SID `166`) | `PID Controller5` ($e_\theta$) |

#### PID Controllers (`slpidlib/PID Controller`)
All six PID controllers share identical configuration in the current model: **Continuous-time**, `P = 5`, `I = 5`, `D = 5`, filter coefficient `N = 100`, `InitialConditionForIntegrator = 0`, `LimitOutput = off`, `AntiWindupMode = none`.

| Block Name | SID | Control Channel | Input Signal | Output Signal | Destination(s) |
| :--- | :---: | :--- | :--- | :--- | :--- |
| `PID Controller` | `133` | Altitude ($Z$) | $e_z = z_d - Z$ | $T$ (Total thrust) | `Rotational Equations` (port 1), `MATLAB Function1` (port 3) |
| `PID Controller1` | `134` | Horizontal $X$ | $e_x = x_d - X$ | $T_x$ | `MATLAB Function1` (port 1) |
| `PID Controller2` | `135` | Horizontal $Y$ | $e_y = y_d - Y$ | $T_y$ | `MATLAB Function1` (port 2) |
| `PID Controller3` | `136` | Yaw ($\psi$) | $e_\psi = \psi_d - \psi$ | $\tau_\psi$ | `Rotational Equations` (port 4) |
| `PID Controller4` | `161` | Roll ($\phi$) | $e_\phi = \phi_d - \phi$ | $\tau_\phi$ | `Rotational Equations` (port 2) |
| `PID Controller5` | `162` | Pitch ($\theta$) | $e_\theta = \theta_d - \theta$ | $\tau_\theta$ | `Rotational Equations` (port 3) |

#### Routing (`Goto` / `From`), Scopes & Workspace Logging
- **Local `Goto` tags at root:** `phi` (`140`), `theta` (`141`), `psi` (`142`), `X` (`147`), `Y` (`148`), `Z` (`153`), `xd` (`169`), `yd` (`176`).
- **Scopes (2 inputs each):**
  - `Scope` (`167`): `X` (in 1) vs `xd` (in 2)
  - `Scope1` (`171`): `Y` (in 1) vs `yd` (in 2)
  - `Scope2` (`179`): `Z` (in 1) vs `zd` (in 2)
- **`To Workspace` blocks:** `xd` (`181`), `yd` (`182`), `zd` (`183`), `psid` (`184`, `SaveFormat = Timeseries`), `X` (`185`), `Y` (`186`), `Z` (`187`).

---

### 4.3 Subsystem: `Rotational Equations` (SID `40`)

- **Inports:** `Thrust` (`41`), `Roll moment` (`42`), `Pitch moment` (`43`), `Yaw moment` (`44`) plus shadow copies `Roll moment1` (`48`), `Pitch moment1` (`49`), `Yaw moment1` (`50`) feeding `Motor_Mixer`.
- **Outports:** `Phi` (`45`), `Theta` (`46`), `Psi` (`47`).
- **Global signal export:** `Goto3` (`94`) broadcasts `Thrust` under global tag `Thrust_total` (`TagVisibility = global`) to `Trasitonal Equations`.
- **Embedded MATLAB Function (`MATLAB Function`, SID `55` -> `Motor_Mixer`):**
  - Inputs: `F_thrust`, `U2` ($\tau_\phi$), `U3` ($\tau_\theta$), `U4` ($\tau_\psi$), `Ct` (`52`), `Cq` (`53`), `L_arm` (`54`, `l`).
  - Outputs: `omega1`, `omega2`, `omega3`, `omega4` (currently unconnected), and `omega_res` (port 5).
  - `omega_res` passes through `Gain3` (SID `56`, `Gain = pi/180`) before entering the roll and pitch gyroscopic product blocks (`Product3` SID `35`, `Product4` SID `37`).
- **Integration chains (all initial conditions = `0`):**
  - **Roll:** `Sum` (`13`, `+-+`) → `Gain` (`10`, `1/Ix`) → `Integrator` (`1`, `dPhi`) → `Integrator1` (`2`, `Phi`).
  - **Pitch:** `Sum1` (`18`, `+++`) → `Gain1` (`11`, `1/Iy`) → `Integrator2` (`3`, `dTheta`) → `Integrator3` (`4`, `Theta`).
  - **Yaw:** `Sum2` (`19`, `++`) → `Gain2` (`12`, `1/Iz`) → `Integrator4` (`5`, `dPsi`) → `Integrator5` (`6`, `Psi`).
- **Constants inside subsystem:**
  - `Constant` (`14`): `Iy-Iz` → Roll inertial coupling (`Product` `24`)
  - `Constant3` (`17`): `Iy-Iz` → Pitch inertial coupling (`Product1` `29`) *(see Issue #1)*
  - `Constant1` (`20`): `Iz-Ix` → Yaw inertial coupling (`Product2` `30`) *(see Issue #1)*
  - `Constant2` (`36`) & `Constant4` (`38`): `Ir` → Roll & pitch gyroscopic terms
  - `Constant5` (`52`): `Ct`, `Constant6` (`53`): `Cq`, `Constant7` (`54`): `l` → `Motor_Mixer`

---

### 4.4 Subsystem: `Trasitonal Equations` (SID `59`)

- **Inports:** `Phi` (`60`), `Theta` (`62`), `Psi` (`63`) plus inport shadows (`Phi1..4`, `Theta1..2`, `Psi1..3`).
- **Global `From` tags:** `From8` (`96`), `From1` (`103`), `From2` (`118`) read `Thrust_total`.
- **Outports:** `X` (`61`), `Y` (`130`), `Z` (`131`).
- **Channels (all integrators initialized to `0`):**
  - **X:** `Add` (`77`, `++`) sums `cos(Phi)*sin(Theta)*cos(Psi)` (`Product` `89`) and `sin(Phi)*sin(Psi)` (`Product1` `91`), scales by `Gain` (`74`, `1/m`), multiplies by `Thrust_total` (`Product2` `97`), integrates twice (`Integrator` `64` → `Integrator1` `65`).
  - **Y:** `Add1` (`108`, `+-`) computes `cos(Phi)*sin(Theta)*sin(Psi)` (`Product4` `107`) minus `sin(Phi)*cos(Psi)` (`Product5` `109`), scales by `Gain3` (`102`, `1/m`), multiplies by `Thrust_total` (`Product3` `101`), integrates twice (`Integrator2` `67` → `Integrator3` `68`).
  - **Z:** `Product6` (`116`) computes `cos(Phi)*cos(Theta)`, multiplies by `Thrust_total` (`Product7` `117`), scales by `Gain2` (`76`, `1/m`), subtracts `Constant` (`123`, `g`) via `Subtract` (`122`, `+-`), integrates twice (`Integrator4` `69` → `Integrator5` `70`).

---

## 5. Parameter Comparison (`UAV_parameters.m` vs `untitled2.m`)

The workspace contains two distinct parameter scripts representing **two different quadrotor airframes**. Only `UAV_parameters.m` matches the variable names referenced inside `UAV_Plant_Model.slx`.

| Quantity | `UAV_parameters.m` (Active Model) | `untitled2.m` (Alternate / Reference) | Units |
| :--- | :--- | :--- | :--- |
| **Roll inertia** | `Ix = 7.5e-3` | `Ix = 3.4e-3` | $\text{kg}\cdot\text{m}^2$ |
| **Pitch inertia** | `Iy = 7.5e-3` | `Iy = 3.4e-3` | $\text{kg}\cdot\text{m}^2$ |
| **Yaw inertia** | `Iz = 1.3e-2` | `Iz = 6.0e-3` | $\text{kg}\cdot\text{m}^2$ |
| **Rotor inertia** | `Ir = 6.5e-5` | `Jtp = 1.302e-6` | $\text{kg}\cdot\text{m}^2$ |
| **Mass** | `m = 0.65` | `m = 0.698` | $\text{kg}$ |
| **Gravity** | `g = 9.81` | `g = 9.81` | $\text{m/s}^2$ |
| **Arm length** | `l = 0.23` | `l = 0.171` | $\text{m}$ |
| **Thrust coeff.** | `Ct = 3.13e-5` *(note: `b` in `.txt`)* | `Kf = 7.6184e-8*(60/(2*pi))^2` ($\approx 6.947\times 10^{-6}$) | $\text{N}/(\text{rad/s})^2$ |
| **Drag/torque coeff.** | `Cq = 7.5e-7` *(note: `d` in `.txt`)* | `Km = 2.6839e-9*(60/(2*pi))^2` ($\approx 2.448\times 10^{-7}$) | $\text{N}\cdot\text{m}/(\text{rad/s})^2$ |
| **Hover thrust** ($mg$) | $6.3765$ *(derived)* | `hover_thrust = 6.8474` | $\text{N}$ |
| **Hover rotor speed** | $\approx 225.7$ ($\approx 2{,}155\text{ RPM}$) *(derived)* | `omega_hover` $\approx 496.4$ ($\approx 4{,}740\text{ RPM}$) | $\text{rad/s}$ |
| **Motor speed limits** | *Not defined* | `omega_min = 115.2`, `omega_max = 900.6` | $\text{rad/s}$ |
| **Sample time** | *Not defined* (solver uses `1e-5` s) | `Ts = 0.01` | $\text{s}$ |
| **Initial state** | Integrators default to `0` | `initial_state = zeros(12,1)` (`[u v w p q r x y z phi theta psi]'`) | — |

> **Note on `untitled2.m`:** Lines 18–19 define `Kf` and `Km`, while the commented-out `constants` cell array at lines 60–80 references `ct` and `cq`. Do **not** run `untitled2.m` before simulating `UAV_Plant_Model.slx`, as it overwrites `Ix`, `Iy`, `Iz`, `m`, and `l` with values from a different quadrotor while leaving `Ir`, `Ct`, and `Cq` undefined.

---

## 6. Known Issues & Modeling Notes

The following discrepancies were identified directly in the XML/EML definitions of `UAV_Plant_Model.slx`:

### 1. Wrong Inertia Difference Constants in Pitch & Yaw Equations (High)
Inside `Rotational Equations` (SID `40`):
- **Pitch coupling (`Constant3`, SID `17`):** Set to `Iy - Iz` ($-5.5\times 10^{-3}$) instead of `Iz - Ix` ($+5.5\times 10^{-3}$). This **reverses the sign** of the pitch inertial coupling term $\frac{I_z - I_x}{I_y}\dot{\phi}\dot{\psi}$.
- **Yaw coupling (`Constant1`, SID `20`):** Set to `Iz - Ix` ($+5.5\times 10^{-3}$) instead of `Ix - Iy` ($0$ for this symmetric quadrotor). This injects a spurious yaw acceleration proportional to $\dot{\phi}\dot{\theta}$.

**Recommended fix:**
- Change `Constant3` (SID `17`) to `Iz - Ix`.
- Change `Constant1` (SID `20`) to `Ix - Iy`.

### 2. Extraneous `pi/180` Scaling on `omega_res` (Medium)
Inside `Rotational Equations`, `Motor_Mixer` outputs `omega_res` already in **rad/s**, because $C_t$ (`3.13e-5`) and $C_q$ (`7.5e-7`) are SI coefficients in $\text{N}/(\text{rad/s})^2$ and $\text{N}\cdot\text{m}/(\text{rad/s})^2$. However, `omega_res` is passed through `Gain3` (SID `56`) with `Gain = pi/180`, reducing the gyroscopic precession term $I_r \dot{\theta}\Omega_{\text{res}}$ and $I_r \dot{\phi}\Omega_{\text{res}}$ by a factor of $\approx 57.3\times$.

**Recommended fix:** Remove `Gain3` (or set `Gain = 1`) unless `omega_res` is converted from deg/s.

### 3. Unguarded Division by Zero ($T = 0$) at $t = 0$ in `MATLAB Function1` (High)
At $t = 0$, $z_d(0) = 0$ and $Z(0) = 0$, so $e_z(0) = 0$ and the altitude PID outputs $T(0) = 0$ (no gravity feedforward $mg$ is added). In `MATLAB Function1`:

```matlab
phid   = (Tx*sin(psid) - Ty*cos(psid)) / T;
thetad = ((Tx*cos(psid) + Ty*sin(psid)) / cos(phid)) / T;
```

Dividing by $T = 0$ (or negative $T$ during descent transients) can yield `NaN`/`Inf` or inverted roll/pitch commands.

**Recommended fix:**
- Add gravity feedforward $m\cdot g$ to the altitude PID output: $T = \max(T_{\min},\; u_z + m g)$ (e.g., $T_{\min} = 0.1\text{ N}$).
- Guard `T` inside `MATLAB Function1` (e.g., `T_safe = max(T, 1e-3);`) and clamp `phid` **before** computing `cos(phid)` so `cos(phid)` cannot vanish near $\pm\pi/2$.

### 4. Unbounded PID Outputs & No Anti-Windup (Medium)
All 6 PID blocks have `LimitOutput = off` and `AntiWindupMode = none`. Large initial errors or aggressive trajectories (such as $z_d = 10t$, climbing at $10\text{ m/s}$) can request negative or physically unattainable thrust/torques and accumulate integrator windup.

### 5. Motor Mixer Sign Convention Difference vs Reference Note (Info)
`Motor_Mixer` in `UAV_Plant_Model.slx` uses:
- `omega1` (`+2*w_sq_pitch`), `omega3` (`-2*w_sq_pitch`), `omega2` (`-2*w_sq_roll`), `omega4` (`+2*w_sq_roll`).

The reference file `4 - From Theory to a Working Simulink Model__10 - Omega.txt` uses the opposite sign on pitch (`omega_3` `+`, `omega_1` `-`) and names the parameters `b`, `d` instead of `Ct`, `Cq`. Both are valid depending on whether positive pitch raises the front or rear motor; ensure consistency if actuator dynamics are later closed around `omega1..omega4`.

### 6. Minor Naming / Hygiene Items (Low)
- Subsystem SID `59` is spelled `Trasitonal Equations` (typo for `Translational Equations`).
- `omega1`–`omega4` outputs of `Motor_Mixer` are unconnected (can be terminated or logged to verify motor speeds stay within physical RPM bounds).
- `To Workspace3` (`psid`) has `SaveFormat = Timeseries` explicitly set, while the other six `To Workspace` blocks leave `SaveFormat` at its Simulink default.

---

## 7. How to Run, Simulation Setup & PID Tuning Tips

### 7.1 Running the Simulation

1. Open MATLAB R2024b (or compatible newer release) and set the current folder to the project root (`UAV_Model`).
2. Load the quadrotor physical parameters into the base workspace:
   ```matlab
   run('UAV_parameters.m')
   ```
3. Open and run the Simulink model:
   ```matlab
   open_system('UAV_Plant_Model')
   out = sim('UAV_Plant_Model');
   ```
4. Inspect tracking performance using `Scope` ($X$ vs $x_d$), `Scope1` ($Y$ vs $y_d$), and `Scope2` ($Z$ vs $z_d$), or plot the logged workspace variables (`X, Y, Z, xd, yd, zd, psid`) in 3D:
   ```matlab
   figure;
   plot3(out.xd.Data, out.yd.Data, out.zd.Data, '--', 'LineWidth', 1.5); hold on;
   plot3(out.X.Data,  out.Y.Data,  out.Z.Data,  '-',  'LineWidth', 1.5);
   grid on; xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
   legend('Reference', 'Actual'); title('Quadrotor 3D Trajectory Tracking');
   ```

### 7.2 Simulation Speed Optimization

Currently `UAV_Plant_Model.slx` uses `ode4` with `FixedStep = 1e-5` s over `50` s (**5 million time steps**), which makes simulation unnecessarily slow for rigid-body quadrotor dynamics whose fastest closed-loop time constants are on the order of tens of milliseconds.

- **Fixed-step recommendation:** Increase `FixedStep` to `1e-3` s (1 kHz) or `5e-4` s (2 kHz) — this gives a **50x–100x speedup** with negligible numerical error (ensure the PID derivative filter `N` satisfies $N \cdot \Delta t \ll 1$, e.g., $N = 100$ works cleanly at $\Delta t = 10^{-3}\text{ s}$).
- **Variable-step alternative:** Switch to `ode45` (`MaxStep = 1e-2`, `RelTol = 1e-4`) for rapid design iteration and tuning.

### 7.3 Cascaded PID Tuning Strategy

All six PID controllers are currently initialized to uniform placeholder gains (`P = 5, I = 5, D = 5, N = 100`). Because this is a **cascaded control architecture**, tune from the **inner loop outward**:

1. **Add gravity feedforward first:** Add `+ m*g` after the $Z$ PID controller and saturate $T \in [0.1,\; T_{\max}]$ so hover requires zero steady-state integrator effort.
2. **Inner attitude loops ($\phi, \theta, \psi$ — `PID Controller4`, `PID Controller5`, `PID Controller3`):**
   - Start with **PD control** (`I = 0`) and set the outer $X, Y$ loops to open/zero reference.
   - Because $I_x = I_y = 7.5\times 10^{-3}\text{ kg}\cdot\text{m}^2$ is very small, `P = 5, D = 5` corresponds to an effective undamped natural frequency $\omega_n = \sqrt{K_p / I_x} \approx 25.8\text{ rad/s}$ and very high damping ratio $\zeta = \frac{K_d}{2\sqrt{K_p I_x}} \approx 12.9$ (heavily overdamped).
   - For a crisp ~5–15 rad/s attitude loop with $\zeta \approx 0.7$–$1.0$:
     - Roll / Pitch: try $K_p \in [0.5,\; 2.0]$, $K_d \in [0.1,\; 0.3]$, small $K_i \in [0,\; 0.2]$.
     - Yaw ($I_z = 1.3\times 10^{-2}$): try $K_p \in [0.5,\; 1.5]$, $K_d \in [0.15,\; 0.4]$, small $K_i \in [0,\; 0.1]$.
3. **Altitude loop ($Z$ — `PID Controller`):**
   - With gravity feedforward $mg$ and mass $m = 0.65\text{ kg}$, try $K_p \in [6,\; 15]$, $K_d \in [4,\; 8]$, $K_i \in [1,\; 3]$ with output saturation and clamping anti-windup enabled.
   - Note that the reference $z_d = 10t$ is a ramp; a pure PID with integral action tracks a constant-velocity ramp with zero steady-state velocity error, though an initial transient spike will occur unless initialized smoothly.
4. **Outer horizontal position loops ($X, Y$ — `PID Controller1`, `PID Controller2`):**
   - Keep outer-loop bandwidth **3x–5x slower** than the inner roll/pitch loops to preserve timescale separation and avoid oscillation.
   - Start with $K_p \in [1.0,\; 3.0]$, $K_d \in [1.5,\; 3.5]$, $K_i \in [0,\; 0.5]$, and enable clamping anti-windup whenever the attitude commands hit the $\pm 30^\circ$ limit in `MATLAB Function1`.
