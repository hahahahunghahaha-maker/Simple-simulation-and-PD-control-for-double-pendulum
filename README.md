# Simple Simulation and PD Control for a Double Pendulum

![MATLAB/Simulink](https://img.shields.io/badge/MATLAB%2FSimulink-R2024b-0076A8?logo=mathworks&logoColor=white)
![Control](https://img.shields.io/badge/Control-Coupled%20PD-2ea44f)
![System](https://img.shields.io/badge/System-3--DOF%20Double--Pendulum%20Crane-orange)

A MATLAB/Simulink project for modeling, simulating, and controlling a planar **double-pendulum overhead crane** (trolley + hook + payload) using a single-loop **coupled-output PD controller** with actuator force saturation and real-time 2D animation.

---

## Table of Contents

- [Overview](#overview)
- [Physical System & Kinematics](#physical-system--kinematics)
- [Control Architecture](#control-architecture)
- [Mathematical Model](#mathematical-model)
  - [Equations of Motion](#equations-of-motion)
  - [Coupled Feedback & PD Control Law](#coupled-feedback--pd-control-law)
- [Simulink Model Breakdown](#simulink-model-breakdown)
- [Default Parameters & Solver Settings](#default-parameters--solver-settings)
- [Getting Started](#getting-started)
- [Customization & Notes](#customization--notes)
- [Repository Structure](#repository-structure)

---

## Overview

A double-pendulum overhead crane is a classic **underactuated nonlinear system**: it has **3 degrees of freedom** (trolley position $`x`$, hook swing angle $`\theta_1`$, and payload swing angle $`\theta_2`$) driven by only **1 control input** (horizontal force $`f`$ applied to the trolley).

This repository provides a self-contained Simulink model (`can_truc.slx`) featuring:

- **Full 3-DOF nonlinear Euler–Lagrange dynamics** with inertia coupling, Coriolis/centrifugal forces, gravity, viscous drag, and joint damping.
- **Coupled-output PD anti-swing control** that combines trolley displacement and both swing angles into a single feedback signal $`y`$.
- **Actuator force saturation** clamping the horizontal control effort within $`[-400,\ 400]\ \text{N}`$.
- **Real-time 2D animation** (`System` figure) rendering the trolley, wheels, hook, payload, two cables, and color-coded motion trajectories.
- **Built-in time scopes** for monitoring state responses and actuator force.

---

## Physical System & Kinematics

```text
          f ──►  ┌──────────┐
    ─────────────┤    m0    ├─────────────► +x (rail)
                 └────┬─────┘
                      │ \
                      │  \ l1
                      │θ1 \
                      │    ● m1 (hook)
                      │    │ \
                      │    │  \ l2
                      │    │θ2 \
                      ▼    │    ● m2 (payload)
                     -y
```

Using the generalized coordinate vector:

```math
\mathbf{q} = \begin{bmatrix}
x \\
\theta_1 \\
\theta_2
\end{bmatrix}
```

- $`x`$: horizontal position of the trolley along the rail (m)
- $`\theta_1`$: swing angle of the first cable / hook measured from the downward vertical (rad)
- $`\theta_2`$: swing angle of the second cable / payload measured from the downward vertical (rad)

The 2D Cartesian positions of the trolley, hook, and payload are:

```math
\begin{aligned}
(x_0,\, y_0) &= (x,\ 0) \\
(x_1,\, y_1) &= (x + l_1 \sin\theta_1,\ -l_1 \cos\theta_1) \\
(x_2,\, y_2) &= (x + l_1 \sin\theta_1 + l_2 \sin\theta_2,\ -l_1 \cos\theta_1 - l_2 \cos\theta_2)
\end{aligned}
```

---

## Control Architecture

```mermaid
flowchart LR
    Ref["Target Position (bplace = 25 m)"] --> Sum["Error e = ref - y"]
    Sum --> PD["PD Controller (Kp = 7, Kd = 30.48, N = 1000)"]
    PD --> Sat["Saturation fmax1 (-400 to 400 N)"]
    Sat --> Scope1["Scope1 (Control Force f)"]
    Sat --> Plant["3-DOF Nonlinear Dynamics (MATLAB Function)"]
    Plant --> Int1["Integrator1 (q_dot)"]
    Int1 --> Int2["Integrator (q)"]
    Int1 --> Plant
    Int2 --> Plant
    Plant --> Scope["Scope (States x, theta1, theta2)"]
    Plant --> Anim["2D Animation (MATLAB Function2 / Graph)"]
    Plant --> Demux["Demux (x, theta1, theta2)"]
    Demux --> Feedback["Coupled Feedback y (MATLAB Function1)"]
    Feedback --> Sum
```

---

## Mathematical Model

### Equations of Motion

The plant block (`MATLAB Function`) solves the 3-DOF nonlinear dynamics for $`\ddot{\mathbf{q}}`$:

```math
\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{V}(\mathbf{q})\dot{\mathbf{q}} + \mathbf{G}(\mathbf{q}) = \mathbf{F}
```

```math
\ddot{\mathbf{q}} = \mathbf{M}(\mathbf{q})^{-1}\Big(\mathbf{F} - \mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} - \mathbf{G}(\mathbf{q}) - \mathbf{V}(\mathbf{q})\dot{\mathbf{q}}\Big)
```

where the generalized force vector is $`\mathbf{F} = [f,\ 0,\ 0]^T`$, and each term is defined as follows:

**Inertia matrix** $`\mathbf{M}(\mathbf{q})`$:

```math
\mathbf{M}(\mathbf{q}) = \begin{bmatrix}
m_0 + m_1 + m_2 & (m_1 + m_2)l_1 \cos\theta_1 & m_2 l_2 \cos\theta_2 \\
(m_1 + m_2)l_1 \cos\theta_1 & (m_1 + m_2)l_1^2 & m_2 l_1 l_2 \cos(\theta_1 - \theta_2) \\
m_2 l_2 \cos\theta_2 & m_2 l_1 l_2 \cos(\theta_1 - \theta_2) & m_2 l_2^2
\end{bmatrix}
```

**Coriolis / centrifugal matrix** $`\mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})`$:

```math
\mathbf{C}(\mathbf{q}, \dot{\mathbf{q}}) = \begin{bmatrix}
0 & -(m_1 + m_2)l_1 \dot{\theta}_1 \sin\theta_1 & -m_2 l_2 \dot{\theta}_2 \sin\theta_2 \\
0 & 0 & -m_2 l_1 l_2 \dot{\theta}_2 \sin(\theta_1 - \theta_2) \\
0 & -m_2 l_1 l_2 \dot{\theta}_1 \sin(\theta_1 - \theta_2) & 0
\end{bmatrix}
```

**Damping matrix** $`\mathbf{V}(\mathbf{q})`$ (viscous damping $`\eta_v`$ and joint damping $`\eta_j`$):

```math
\mathbf{V}(\mathbf{q}) = \begin{bmatrix}
3\eta_v + \eta_j & 2\eta_v l_1 \cos\theta_1 & \eta_v l_2 \cos\theta_2 \\
2\eta_v l_1 \cos\theta_1 & 2\eta_v l_1^2 + \eta_j & \eta_v l_1 l_2 \cos(\theta_1 - \theta_2) \\
\eta_v l_2 \cos\theta_2 & \eta_v l_1 l_2 \cos(\theta_1 - \theta_2) & \eta_v l_2^2 + \eta_j
\end{bmatrix}
```

**Gravity vector** $`\mathbf{G}(\mathbf{q})`$:

```math
\mathbf{G}(\mathbf{q}) = \begin{bmatrix}
0 \\
(m_1 + m_2) g l_1 \sin\theta_1 \\
m_2 g l_2 \sin\theta_2
\end{bmatrix}
```

### Coupled Feedback & PD Control Law

To suppress both swing angles while driving the trolley to the target position $`x_{\text{ref}}`$, `MATLAB Function1` computes the coupled feedback signal $`y`$:

```math
y = x + a\left(b\sin\theta_1 + \sin\theta_2\right), \qquad b = \frac{(m_1 + m_2)l_1}{m_2 l_2}
```

With the default parameters, $`b = 4.8`$ and $`a = -1.5`$. The tracking error $`e(t) = x_{\text{ref}} - y(t)`$ drives a continuous-time parallel PD controller with derivative filter coefficient $`N`$:

```math
U(s) = \left(K_p + K_d \frac{N}{1 + N/s}\right) E(s)
```

Finally, the saturation block (`fmax1`) limits the applied horizontal force:

```math
f(t) = \operatorname{sat}_{[-400,\, 400]}\big(u(t)\big)
```

---

## Simulink Model Breakdown

All simulation blocks are self-contained inside `can_truc.slx`:

| Simulink Block | Function / Type | Role in Model |
| :--- | :--- | :--- |
| `MATLAB Function` | `fcn` | Computes $`\ddot{\mathbf{q}}`$ from the 3-DOF Euler–Lagrange matrices $`\mathbf{M}, \mathbf{C}, \mathbf{V}, \mathbf{G}, \mathbf{F}`$ |
| `Integrator1`, `Integrator` | Continuous Integrator | Integrates $`\ddot{\mathbf{q}} \to \dot{\mathbf{q}} \to \mathbf{q}`$ (default initial state: $`[0,\ 0,\ 0]^T`$) |
| `Demux` | Signal Routing | Splits $`\mathbf{q}`$ into $`x`$, $`\theta_1`$, and $`\theta_2`$ for coupled feedback |
| `MATLAB Function1` | `fcn` | Computes coupled feedback signal $`y = x + a(b\sin\theta_1 + \sin\theta_2)`$ |
| `Sum1` | Sum (`\|+-`) | Computes tracking error $`e = \text{bplace} - y`$ |
| `PID Controller` | Parallel Continuous PID | PD controller (`P = 7`, `I = 0`, `D = 30.48`, `N = 1000`) |
| `fmax1` | Saturation | Clamps control force $`f`$ within $`[-400,\ 400]\ \text{N}`$ |
| `MATLAB Function2` | `Graph` | Real-time 2D animation of trolley, wheels, hook, payload, cables, and trails |
| `Scope` | Time Scope | Plots generalized states $`\mathbf{q} = [x,\ \theta_1,\ \theta_2]^T`$ |
| `Scope1` | Time Scope | Plots saturated actuator force $`f(t)`$ |

---

## Default Parameters & Solver Settings

### Physical & Control Parameters

| Category | Block / Symbol | Default Value | Unit | Description |
| :--- | :--- | :---: | :---: | :--- |
| **Masses** | `m0` | `10` | kg | Trolley mass |
| | `m1` | `12` | kg | First pendulum (hook) mass |
| | `m2` | `20` | kg | Second pendulum (payload) mass |
| **Geometry** | `l1` | `1.5` | m | First cable length (trolley to hook) |
| | `l2` | `0.5` | m | Second cable length (hook to payload) |
| **Gravity** | `g` | `9.8` | $`\text{m/s}^2`$ | Gravitational acceleration (defined in `MATLAB Function`) |
| **Damping** | `eta_v` | `0.05` | — | Viscous damping coefficient |
| | `eta_j` | `0.02` | — | Joint damping coefficient |
| **Reference** | `bplace` | `25` | m | Target trolley position $`x_{\text{ref}}`$ |
| **Feedback** | `Constant` (`a`) | `-1.5` | — | Coupled swing feedback gain |
| **Controller** | `PID Controller` | `P = 7`, `I = 0`, `D = 30.48`, `N = 1000` | — | Continuous parallel PD gains & filter coefficient |
| **Actuator** | `fmax1` | `[-400, 400]` | N | Control force saturation limits |

### Solver Configuration

| Setting | Value |
| :--- | :--- |
| **MATLAB / Simulink Version** | R2024b (24.2) |
| **Start / Stop Time** | `0.0` s to `30` s |
| **Solver** | `VariableStepAuto` |
| **Relative Tolerance** | `1e-3` |
| **Absolute Tolerance** | `auto` |

---

## Getting Started

### Requirements

- **MATLAB & Simulink R2024b** (or newer)  
  *(To open in an earlier MATLAB release, export `can_truc.slx` to a compatible version from R2024b.)*
- No additional toolboxes are required beyond base MATLAB and Simulink.

### How to Run

1. **Clone the repository:**
   ```bash
   git clone https://github.com/hahahahunghahaha-maker/Simple-simulation-and-PD-control-for-double-pendulum.git
   cd Simple-simulation-and-PD-control-for-double-pendulum
   ```

2. **Open the model in MATLAB:**
   ```matlab
   open_system('can_truc.slx')
   ```

3. **Run the simulation:**
   - Click **Run** on the Simulink toolbar, or run from the MATLAB Command Window:
     ```matlab
     sim('can_truc')
     ```

4. **Inspect the outputs:**
   - **Figure `System`**: Real-time 2D animation with motion trails — crimson (trolley), teal (hook), and orange (payload).
   - **`Scope`**: Trolley displacement $`x`$ and swing angles $`\theta_1, \theta_2`$.
   - **`Scope1`**: Control force $`f(t)`$ after saturation.

---

## Customization & Notes

- **Animation viewport (`xlim`):** In `MATLAB Function2` (`Graph`), the horizontal view is initialized to `xlim([-2 15])` while `bplace` defaults to `25`. Increase the upper bound (e.g., `xlim([-2 28])`) inside `Graph` if you want the full travel to remain inside the initial frame without manually panning.
- **Re-running the animation:** `Graph` uses a `persistent is_init` flag to create the figure once. If you close the `System` window between runs and it does not reopen, reset the persistent state (or run `bdclose all` and reopen `can_truc.slx`).
- **Tuning control performance:**
  - Adjust `P`, `D`, and `N` in `PID Controller` to balance settling speed, swing damping, and control effort.
  - Tune the coupling gain `a` (`Constant` block) to adjust swing-angle weighting in the feedback loop.
  - Set non-zero initial states or velocities in `Integrator` ($`\mathbf{q}(0)`$) and `Integrator1` ($`\dot{\mathbf{q}}(0)`$) to test disturbance rejection from initial swing angles.
- **Faster batch simulations:** Comment out or disconnect `MATLAB Function2` (`Graph`) when running parameter sweeps without live plotting.

---

## Repository Structure

```text
Simple-simulation-and-PD-control-for-double-pendulum/
├── can_truc.slx   # Self-contained Simulink model (dynamics, PD controller, scopes, 2D animation)
└── README.md      # Project documentation
```
