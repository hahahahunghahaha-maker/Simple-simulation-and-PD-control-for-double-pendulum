# Simple Simulation and PD Control for a Double Pendulum

A MATLAB/Simulink simulation and PD control model for a 2D **double-pendulum overhead crane** (trolley with a two-stage pendulum: hook + payload), featuring coupled swing-damping feedback, actuator force saturation, and real-time 2D animation.

## Overview

The system models an underactuated planar cart–double-pendulum mechanism driven by a horizontal force $f$ applied to the trolley. To achieve simultaneous trolley positioning and anti-swing damping using a single PD controller, the feedback loop uses a **coupled output signal** that combines trolley displacement with both pendulum swing angles.

### Key Features

- **Nonlinear Euler–Lagrange Dynamics:** Full 3-DOF coupled equations of motion including inertia, Coriolis/centrifugal effects, gravity, viscous drag, and joint damping.
- **Coupled-Output PD Control:** Single-loop continuous-time PD controller acting on a composite position-and-swing feedback signal.
- **Actuator Saturation:** Control force limited to $`[-400,\ 400]\ \text{N}`$.
- **Real-Time 2D Animation:** Live MATLAB figure (`System`) rendering the trolley, wheels, hook, payload, cables, and motion trajectories.
- **Built-in Scopes:** Ready-to-view plots for state responses, control force, and tracking error.

## Repository Structure

```text
Simple-simulation-and-PD-control-for-double-pendulum/
├── can_truc.slx   # Main Simulink model (dynamics, PD controller, scopes, 2D animation)
└── README.md
```

## Control Architecture

```mermaid
flowchart LR
    Ref["Target Position (bplace = 25)"] --> Sum["Error e = ref - y"]
    Sum --> PD["PD Controller (Kp = 7, Kd = 30.48, N = 1000)"]
    Sum --> Scope2["Scope2 (Error e)"]
    PD --> Sat["Saturation fmax1 (-400 to 400 N)"]
    Sat --> Scope1["Scope1 (Control Force f)"]
    Sat --> Plant["Double Pendulum Dynamics (MATLAB Function)"]
    Plant --> Int1["Integrator (q_dot)"]
    Int1 --> Int2["Integrator (q)"]
    Int1 --> Plant
    Int2 --> Plant
    Plant --> Scope["Scope (States q)"]
    Plant --> Anim["2D Animation (Graph)"]
    Plant --> Demux["Demux (x, theta1, theta2)"]
    Demux --> Feedback["Coupled Feedback y (MATLAB Function1)"]
    Feedback --> Sum
```

## Mathematical Model

### Generalized Coordinates

```math
\mathbf{q} = \begin{bmatrix}
x \\
\theta_1 \\
\theta_2
\end{bmatrix}
```

- $`x`$: horizontal position of the trolley (m)
- $`\theta_1`$: swing angle of the first pendulum / hook (rad)
- $`\theta_2`$: swing angle of the second pendulum / payload (rad)

### Equations of Motion

The plant (`MATLAB Function`) solves the nonlinear dynamics:

```math
\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{V}(\mathbf{q})\dot{\mathbf{q}} + \mathbf{G}(\mathbf{q}) = \mathbf{F}
```

where $`\mathbf{F} = [f,\ 0,\ 0]^T`$, and:

**Inertia matrix** $`\mathbf{M}(\mathbf{q})`$:

```math
\begin{aligned}
M_{11} &= m_0 + m_1 + m_2 \\
M_{22} &= (m_1 + m_2)l_1^2, \qquad M_{33} = m_2 l_2^2 \\
M_{12} &= M_{21} = (m_1 + m_2)l_1 \cos\theta_1 \\
M_{13} &= M_{31} = m_2 l_2 \cos\theta_2 \\
M_{23} &= M_{32} = m_2 l_1 l_2 \cos(\theta_1 - \theta_2)
\end{aligned}
```

**Coriolis / centrifugal matrix** $`\mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})`$:

```math
\begin{aligned}
C_{12} &= -(m_1 + m_2)l_1 \dot{\theta}_1 \sin\theta_1, & C_{13} &= -m_2 l_2 \dot{\theta}_2 \sin\theta_2 \\
C_{23} &= -m_2 l_1 l_2 \dot{\theta}_2 \sin(\theta_1 - \theta_2), & C_{32} &= -m_2 l_1 l_2 \dot{\theta}_1 \sin(\theta_1 - \theta_2)
\end{aligned}
```

**Gravity vector** $`\mathbf{G}(\mathbf{q})`$:

```math
\mathbf{G}(\mathbf{q}) = \begin{bmatrix}
0 \\
(m_1 + m_2) g l_1 \sin\theta_1 \\
m_2 g l_2 \sin\theta_2
\end{bmatrix}
```

**Damping matrix** $`\mathbf{V}(\mathbf{q})`$: Incorporates both viscous damping $`\eta_v`$ and joint damping $`\eta_j`$.

### Coupled Feedback & PD Control Law

The feedback block (`MATLAB Function1`) computes the coupled output signal:

```math
y = x + a\left(b\sin\theta_1 + \sin\theta_2\right), \qquad b = \frac{(m_1 + m_2)l_1}{m_2 l_2}
```

The tracking error $`e = x_{\text{ref}} - y`$ is fed into a parallel continuous-time PD controller (with derivative filter coefficient $`N`$):

```math
u(s) = \left(K_p + K_d \frac{N}{1 + N/s}\right) E(s)
```

followed by force saturation $`f = \operatorname{sat}_{[-400,\ 400]}(u)`$.

## Default Parameters

| Category | Block / Parameter | Value | Description |
| :--- | :--- | :---: | :--- |
| **Physical** | `m0` | `10` | Trolley mass (kg) |
| | `m1` | `12` | First pendulum / hook mass (kg) |
| | `m2` | `20` | Second pendulum / payload mass (kg) |
| | `l1` | `1.5` | First cable length (m) |
| | `l2` | `0.5` | Second cable length (m) |
| | `g` | `9.8` | Gravitational acceleration ($`\text{m/s}^2`$) |
| **Damping** | `eta_v` | `0.05` | Viscous damping coefficient |
| | `eta_j` | `0.02` | Joint damping coefficient |
| **Control** | `bplace` | `25` | Target trolley position $`x_{\text{ref}}`$ (m) |
| | `Constant` (`a`) | `-1.5` | Swing coupling gain |
| | `PID Controller` | `P = 7`, `I = 0`, `D = 30.48`, `N = 1000` | Continuous-time parallel PD gains |
| | `fmax1` | `[-400, 400]` | Control force saturation limits (N) |
| **Solver** | Stop Time | `30` s | Simulation duration (`0.0` to `30` s) |
| | Solver | `VariableStepAuto` | Relative tolerance `1e-3`, `AbsTol = auto` |

## Getting Started

### Requirements

- **MATLAB & Simulink R2024b** (version 24.2) or later  
  *(Opening in an earlier release requires exporting the model to a compatible version from R2024b.)*

### How to Run

1. Clone this repository:
   ```bash
   git clone https://github.com/hahahahunghahaha-maker/Simple-simulation-and-PD-control-for-double-pendulum.git
   cd Simple-simulation-and-PD-control-for-double-pendulum
   ```
2. Open MATLAB and load the Simulink model:
   ```matlab
   open_system('can_truc.slx')
   ```
3. Click **Run** in Simulink (or run `sim('can_truc')` from the MATLAB Command Window).
4. Observe the results:
   - **Figure `System`**: Real-time 2D animation of the trolley, hook, payload, and their trajectories.
   - **`Scope`**: System states $`[x,\ \theta_1,\ \theta_2]^T`$ over time.
   - **`Scope1`**: Saturated control force $`f(t)`$.
   - **`Scope2`**: Coupled tracking error $`e(t)`$.

## Customization

- **Change target position:** Edit the `bplace` Constant block. *(Note: The animation `xlim` in `MATLAB Function2` (`Graph`) is set to `[-2 15]` by default — adjust `xlim` inside `Graph` if you want the full travel up to `bplace = 25` to remain inside the initial viewport.)*
- **Tune controller performance:** Adjust `P`, `D`, and `N` inside the `PID Controller` block, or modify the coupling gain `a` (`Constant` block) and actuator limits (`fmax1`).
- **Modify physical system:** Update the `m0`, `m1`, `m2`, `l1`, `l2`, `eta_v`, and `eta_j` Constant blocks directly in the top-level diagram.
