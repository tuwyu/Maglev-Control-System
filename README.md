# Magnetic Levitation Control System

### Mathematical Modeling | Modern Control | State Estimation | Nonlinear Simulation

![MATLAB](https://img.shields.io/badge/MATLAB-R2023b-blue)
![Simulink](https://img.shields.io/badge/Simulink-Simulation-orange)
![Control](https://img.shields.io/badge/Control-Pole%20Placement%20%26%20LQI-blue)
![Status](https://img.shields.io/badge/Status-Simulation%20Verified-success)

A simulation-based engineering project focused on the mathematical modeling, stabilization and position control of an inherently unstable single-axis magnetic levitation system.

The project combines state-space modeling, pole placement, integral control, optimal control, state estimation and nonlinear simulation within a reproducible MATLAB and Simulink environment.

---

## 1. Quick Start — Start Here

> **IMPORTANT: Run `Maglev_main.m` before opening and manually executing any Simulink model.**

### Option A — MATLAB Project (Recommended)

1. Open `MaglevControlSystem.prj` in MATLAB R2023b.
2. Navigate to the Project Shortcuts section.
3. Execute the `Maglev_main` shortcut.

### Option B — Command Window

1. Open MATLAB R2023b.
2. Set the folder containing `Maglev_main.m` as the Current Folder.
3. Execute:

```matlab
Maglev_main
```

The main entry point automatically initializes the physical parameters, calculates the equilibrium point, constructs the state-space matrices, designs the controllers, initializes the state observer, executes all 15 calculation stages and runs the relevant Simulink simulations.

All generated figures, numerical results and calculation logs are automatically saved.

No separate setup command is required.

### Software Requirements

- MATLAB R2023b
- Simulink
- Control System Toolbox
- Symbolic Math Toolbox

### Execution Options

| Command | Description |
|---|---|
| `Maglev_main` | Complete execution with figures displayed |
| `Maglev_main(true)` | Complete execution with figures displayed |
| `Maglev_main(false)` | Complete execution without retaining figure windows |
| `Maglev_setup` | Path configuration for individual script execution |

The Simulink models require parameters, controller gains and observer matrices initialized in the MATLAB base workspace. Running them independently before initialization may result in undefined-variable errors.

---

## 2. Project Highlights

| Component | Implementation |
|---|---|
| Physical system | Single-axis electromagnetic levitation |
| Mathematical model | Nonlinear state-space representation |
| Control methods | Pole Placement and LQI |
| State estimation | Full-order state observer |
| Stability verification | Eigenvalue and Lyapunov analysis |
| Calculation stages | 15 |
| Simulink models | 5 |
| Final controller architectures | 2 |
| Result management | Automated and timestamped |

## 3. System Description

The magnetic levitation system consists of an electromagnetic actuator and a ferromagnetic ball.

The applied coil voltage regulates the electromagnetic force required to counteract gravity. Since the open-loop system is unstable, feedback control is necessary to maintain the desired position.

### System Variables

| Variable | Description | Unit |
|---|---|---|
| x | Ball position | m |
| v | Ball velocity | m/s |
| i | Coil current | A |
| V | Applied voltage | V |

Ball position is the measured output, while the applied voltage is the control input. A full-order state observer estimates the system states using the measured position and control input.

### Nominal Operating Point

| Parameter | Value |
|---|---:|
| Equilibrium position | 10 mm |
| Equilibrium velocity | 0 m/s |
| Equilibrium current | 1.4294 A |
| Equilibrium voltage | 15.723 V |
| Ball mass | 0.068 kg |
| Coil inductance | 0.4125 H |
| Coil resistance | 10 Ω |
| Series resistance | 1 Ω |

## 4. Design Requirements

| Performance Metric | Requirement |
|---|---:|
| Settling time | ≤ 0.30 s |
| Maximum overshoot | ≤ 10% |
| Final position error | ≤ 0.01 mm |
| Maximum current magnitude | ≤ 3 A |
| Maximum voltage magnitude | ≤ 24 V |
| Closed-loop stability | Stable |

## 5. Control Architectures

Two final observer-based controllers are implemented.

### Controller A — Pole Placement with Integral Action

- State feedback through pole placement
- Closed-loop pole assignment
- Integral action for reference tracking
- Full-order state observer

### Controller B — Linear Quadratic Integral Control (LQI)

- Augmented state-space model
- Quadratic state and control-input weighting
- Algebraic Riccati equation
- Integral action for reference tracking
- Full-order state observer

Both architectures are evaluated using the same nonlinear magnetic levitation plant.

## 6. Engineering Workflow

```mermaid
flowchart TD
    A[Physical System Parameters] --> B[Nonlinear Mathematical Model]
    B --> C[Equilibrium and Linearization]
    C --> D[Controllability and Observability]
    D --> E[Pole Placement]
    E --> F[Integral Action]
    F --> G[Full-Order State Observer]
    F --> H[LQR with Integral Action]
    G --> I[Observer-Based Pole Placement]
    G --> J[Observer-Based LQI]
    H --> J
    I --> K[Nonlinear Simulink Comparison]
    J --> K
    K --> L[Performance Evaluation]
```

The complete 15-stage calculation sequence and individual script descriptions are documented in the [Project Map](06_Documentation/Project_Map.txt).

---

## 7. Simulation Results

### 7.1 Final Nonlinear Controller Comparison

![Final Nonlinear Controller Comparison](assets/Final_Nonlinear_Controller_Comparison.png)

Both final controllers are evaluated using the nonlinear Simulink plant with an active full-order state observer.

Simulation conditions:

- Initial position: 10 mm
- Reference position: 10.5 mm
- Reference step: 0.5 mm
- Simulation duration: 1 s
- Measurement noise: Disabled
- External disturbance: None

| Performance Metric | Pole Placement + Integral | LQI |
|---|---:|---:|
| Settling time (s) | 0.28438 | **0.21562** |
| Maximum overshoot (%) | 2.1345 | **1.4009** |
| Final tracking error (mm) | 5.3742e-08 | 8.6149e-09 |
| Tracking RMSE (mm) | 0.13723 | 0.13663 |
| Peak current (A) | 1.5030 | 1.5023 |
| Peak voltage (V) | 17.631 | 17.648 |
| Requirements satisfied | Yes | Yes |

Both controllers include full-order state estimation.

Under the evaluated nominal simulation conditions, the LQI-based controller achieves:

- **24.18% shorter settling time**
- **34.37% lower maximum overshoot**

Both controllers satisfy the specified performance requirements.

### 7.2 Nominal Linear Controller Comparison

![Linear Controller Comparison](assets/Final_Linear_Controller_Comparison.png)

This comparison evaluates both integral controllers using the linearized system with full-state feedback and without measurement noise.

| Performance Metric | Pole Placement + Integral | LQI |
|---|---:|---:|
| Settling time (s) | 0.289 | 0.278 |
| Maximum overshoot (%) | 4.0824 | 2.3273 |
| Peak current (A) | 1.5048 | 1.5030 |
| Peak voltage (V) | 16.5935 | 16.5562 |

### 7.3 State Observer Performance

![State Observer Estimation](assets/Observer_Estimation.png)

The full-order state observer is evaluated separately in a linear simulation with simulated position measurement noise.

| Estimation Metric | Result |
|---|---:|
| Position RMSE | 0.007182 mm |
| Velocity RMSE | 0.544269 mm/s |
| Current RMSE | 0.000248 A |
| Estimated observer settling time | 0.0833 s |
| Position sensor noise standard deviation | 0.0100 mm |

### 7.4 Linear and Nonlinear Model Comparison

![Linear and Nonlinear Comparison](assets/Linear_Nonlinear_Comparison.png)

The selected full-state feedback controller is evaluated using both the linearized MATLAB model and the nonlinear Simulink model.

| Performance Metric | Linear Model | Nonlinear Model |
|---|---:|---:|
| Settling time (s) | 0.29500 | 0.29526 |
| Maximum overshoot (%) | 5.6685 | 5.6802 |
| Peak current (A) | 1.4495 | 1.4495 |
| Peak voltage (V) | 16.753 | 16.753 |

The responses demonstrate close agreement around the selected operating point.

### 7.5 Disturbance Rejection

![Disturbance Rejection](assets/Disturbance_Comparison.png)

A separate linear disturbance rejection test evaluates the contribution of integral action to reducing steady-state position error caused by a constant force disturbance.

## 8. Stability Verification

The project includes:

- Open-loop eigenvalue analysis
- Controllability and observability verification
- Augmented-system controllability analysis
- Closed-loop pole verification
- Algebraic Riccati equation verification
- Observer error dynamics analysis
- Lyapunov stability verification

| System | Nominal Linear Stability |
|---|---|
| Pole Placement | Asymptotically stable |
| Integral Controller | Asymptotically stable |
| Observer Error Dynamics | Asymptotically stable |
| LQR with Integral Action | Asymptotically stable |
| Observer-Based Integral Controller | Asymptotically stable |
| Observer-Based LQI | Asymptotically stable |

All six evaluated nominal linear systems satisfy the corresponding Lyapunov stability conditions.

---

## 9. Repository Structure

```text
Maglev-Control-System/
│
├── START_HERE.txt
├── README.md
├── MaglevControlSystem.prj
├── Maglev_main.m
├── Maglev_setup.m
│
├── assets/
├── resources/
├── 00_Utilities/
├── 01_System_Model/
├── 02_Controllers/
├── 03_Simulink/
├── 04_Tests/
├── 05_Results/
│   ├── Archive/
│   └── Runs/
└── 06_Documentation/
    └── Project_Map.txt
```

| Directory | Responsibility |
|---|---|
| `assets/` | README figures and visual documentation |
| `resources/` | MATLAB Project metadata |
| `00_Utilities/` | Shared output-management utilities |
| `01_System_Model/` | Physical parameters and mathematical modeling |
| `02_Controllers/` | Controller design and state estimation |
| `03_Simulink/` | Nonlinear system and controller implementations |
| `04_Tests/` | Parametric studies and performance comparisons |
| `05_Results/` | Historical and generated results |
| `06_Documentation/` | Project documentation |

## 10. Simulink Models

The five Simulink models represent successive stages of controller development.

| Model | Purpose |
|---|---|
| `Maglev_nonlinear.slx` | Open-loop nonlinear plant |
| `Maglev_statefeedback.slx` | Full-state feedback stabilization |
| `Maglev_integral_control.slx` | Integral reference tracking |
| `Maglev_observer_control.slx` | Observer-based integral pole placement |
| `Maglev_lqr_control.slx` | Observer-based LQI |

After executing `Maglev_main`, individual models can be opened using:

```matlab
open_system('Maglev_nonlinear')
open_system('Maglev_statefeedback')
open_system('Maglev_integral_control')
open_system('Maglev_observer_control')
open_system('Maglev_lqr_control')
```

Use the Simulink Run button to execute the selected model.

Earlier models are intentionally retained to demonstrate the progressive development of the control system.

## 11. Automated Result Management

Every execution creates a separate timestamped result directory.

```text
05_Results/Runs/Run_YYYYMMDD_HHMMSS/
│
├── Figures/
├── Tables/
├── Simulation_Data/
└── Calculation_Logs/
    └── All_Calculations.txt
```

| Output Format | Contents |
|---|---|
| PNG | Response plots and comparison figures |
| CSV | Numerical performance tables |
| MAT | Simulation data and calculation results |
| TXT | Complete calculation transcript |

The result directory and calculation-log path are displayed in the Command Window at the end of execution.

Historical design iterations are preserved separately in the Archive directory.

## 12. Reproducibility

The calculation pipeline was verified in MATLAB R2023b on December 13, 2026, following a clean workspace initialization.

The verified reference execution completed all 15 calculation stages and generated:

- 16 PNG figures
- 7 CSV tables
- 7 MAT files
- 1 complete calculation log

The reported final controller performance results were reproduced following the final Simulink model cleanup.

## 13. Troubleshooting

| Issue | Recommended Action |
|---|---|
| Undefined workspace variables | Run `Maglev_main` first |
| Missing script or function | Verify the Current Folder and run `Maglev_setup` |
| Figures are not retained | Run `Maglev_main(true)` |
| Missing MATLAB functions | Verify the required toolboxes |
| Unexpected numerical results | Avoid mixing different project versions |

## 14. Interactive Maglev Virtual Laboratory

![Maglev Virtual Laboratory](assets/Unity_LQI.png)

An interactive 3D simulation developed using Unity
and C#, featuring:

- Observer-based Pole Placement and LQI controllers
- Nonlinear simulation with a fixed-step RK4 solver
- Adjustable reference position
- Simulated sensor noise and force disturbances
- Real-time telemetry and response plots
- CSV data export
- Interactive experiment controls

[Explore the Unity Virtual Laboratory](07_Unity_Virtual_Lab/README.md)

The application operates independently of MATLAB
and serves as a supplementary visualization and
simulation environment.

### Download and Run the Windows Application

1. Open the [GitHub Release v1.0.0](https://github.com/tuwyu/Maglev-Control-System/releases/tag/v1.0.0).
2. Download Maglev_Virtual_Lab_Windows_v1.0.0.zip.
3. Extract all files into a folder.
4. Launch MaglevVirtualLab.exe.
5. Select a controller and press Run.

No MATLAB, Simulink or Unity Editor installation is required.

Keep all extracted files and folders together.

## 15. Scope and Limitations

This project is a simulation-based control engineering study.

- The nonlinear plant is based on a mathematical representation of the physical system.
- Measurement noise is simulated rather than experimentally measured.
- Disturbance rejection is evaluated using the linear system.
- The final nonlinear comparison is conducted under nominal noise-free and disturbance-free conditions.
- Tracking RMSE is calculated over recorded simulation samples.
- Lyapunov verification applies to nominal linear homogeneous dynamics.
- Global nonlinear stability is not established.
- Independent high-fidelity Simscape validation and experimental hardware validation have not been performed.

The reported results are specific to the evaluated models, parameters and simulation conditions.

## 16. Academic Context

**Muğla Sıtkı Koçman University**

Department of Electrical and Electronics Engineering

Undergraduate Control Systems Course Project

AI-assisted support was used for project organization, debugging, software workflow improvements and documentation assistance. Such assistance should be disclosed in accordance with the academic requirements of the course.

---

**Magnetic Levitation Control System**

Modeling | Control | State Estimation | Simulation

## Project Authors

This project was collaboratively developed by:

- Tuyan Alimler
- Elif Ergen

Department of Electrical and Electronics Engineering  
Muğla Sıtkı Koçman University  
EEE4525 Control System Design Course Project — 2026