\# Maglev Virtual Laboratory



\### Interactive 3D Simulation for Control Systems Engineering



!\[Unity](https://img.shields.io/badge/Unity-6000.6.12f1-black)

!\[Language](https://img.shields.io/badge/Language-C%23-512BD4)

!\[Solver](https://img.shields.io/badge/Solver-RK4-blue)

!\[Control](https://img.shields.io/badge/Control-Pole%20Placement%20%26%20LQI-orange)

!\[Platform](https://img.shields.io/badge/Platform-Windows-0078D4)



An interactive three-dimensional virtual laboratory for exploring the dynamic behavior, stabilization and position control of a single-axis magnetic levitation system.



The application extends the accompanying MATLAB and Simulink control engineering project into an interactive simulation environment, allowing users to investigate controller behavior, reference tracking, state estimation, measurement noise and external disturbances.



\[Back to the main MATLAB and Simulink project](../README.md)



\---

\## Laboratory Preview



\### Pole Placement with Integral Action



!\[Pole Placement](../assets/Unity\_Pole\_Placement.png)



\### Linear Quadratic Integral Control (LQI)



!\[LQI](../assets/Unity\_LQI.png)



Both modes provide interactive 3D visualization,

live telemetry, configurable experimental conditions,

real-time response plots and CSV data export.



\## Quick Start



\### Requirements



\- Unity Editor 6000.6.12f1

\- Unity Hub

\- Windows Build Support for standalone Windows builds



\### Running from Unity Editor



1\. Clone or download the complete Maglev Control System repository.

2\. Open Unity Hub.

3\. Select \*\*Add → Add project from disk\*\*.

4\. Select the `07\_Unity\_Virtual\_Lab` directory.

5\. Open the project using Unity 6000.6.12f1.

6\. Open `Assets/MaglevLab.unity`.

7\. Press \*\*Play\*\* in the Unity Editor.

8\. Select a controller and press \*\*Run\*\* in the virtual laboratory interface.



The laboratory scene and simulation interface are initialized programmatically at runtime.



MATLAB is not required to execute the Unity simulation. The physical parameters, controller gains and observer matrices are implemented directly in C#.



\---



\## Project Highlights



| Component | Implementation |

|---|---|

| Simulation environment | Unity |

| Programming language | C# |

| Physical model | Nonlinear electromagnetic levitation |

| Numerical integration | Fourth-order Runge–Kutta |

| Integration time step | 1 ms |

| Control architectures | Pole Placement + Integral, LQI |

| State estimation | Full-order Luenberger observer |

| Measurement noise | Configurable Gaussian noise |

| External disturbances | Constant force and force pulse |

| Visualization | Interactive 3D laboratory |

| Data acquisition | Live telemetry and response plots |

| Data export | CSV |



\## Interactive Laboratory



The virtual laboratory provides a unified interface for controlling experiments, observing the physical system and analyzing dynamic responses.



\### 3D System Visualization



\- Electromagnetic actuator and levitating ball

\- Dynamic visualization of the air gap

\- Reference position visualization

\- Close-up inspection of the levitation gap

\- Live system telemetry

\- Magnetic force and gravitational force information



\### Experiment Controls



| Control | Function |

|---|---|

| Pole Placement + I | Select the pole placement controller |

| LQR + Integral (LQI) | Select the optimal integral controller |

| Reference air gap | Adjust the desired position between 9 and 11 mm |

| Position sensor noise | Enable or disable simulated measurement noise |

| Constant downward force | Apply a continuous external disturbance |

| Force Pulse | Apply a 0.2-second force disturbance |

| Close-up view | Inspect the levitation gap |

| Playback speed | Adjust simulation playback from 0.1× to 1× |

| Run / Pause | Start or pause the experiment |

| Reset | Restore nominal initial conditions |

| Export Response Data | Save recorded experimental data as CSV |

| Exit | Close the standalone application |



Changing the active controller resets the experiment, allowing separate tests to begin from consistent initial conditions.



\## Control System Architecture



Both controller implementations use the nonlinear magnetic levitation plant, integral reference tracking and a full-order state observer.



```mermaid

flowchart TD

&#x20;   R\[Reference Position] --> E\[Tracking Error]

&#x20;   E --> I\[Integral Action]

&#x20;   I --> C\[Selected Controller]

&#x20;   C --> V\[Voltage Saturation]

&#x20;   V --> P\[Nonlinear Maglev Plant]

&#x20;   P --> S\[Position Measurement]

&#x20;   N\[Sensor Noise] --> S

&#x20;   D\[External Force] --> P

&#x20;   S --> O\[Full-Order State Observer]

&#x20;   V --> O

&#x20;   O --> C

&#x20;   S --> E

&#x20;   P --> T\[Telemetry and Response Plots]

&#x20;   O --> T

&#x20;   T --> CSV\[CSV Data Export]

```



\### Controller A — Pole Placement with Integral Action



A state-feedback controller based on the closed-loop pole assignment developed in the MATLAB project.



Integral action is included to improve reference tracking and disturbance rejection.



\### Controller B — Linear Quadratic Integral Control



An augmented LQR controller incorporating integral action and gains obtained from the corresponding MATLAB control design.



\### Full-Order State Observer



Both controllers use a full-order Luenberger observer to estimate:



\- Ball position

\- Ball velocity

\- Coil current



The observer receives the simulated position measurement and applied control voltage.



\## Physical System Model



The application implements a nonlinear electromechanical model of a single-axis magnetic levitation system.



| Parameter | Value |

|---|---:|

| Ball mass | 0.068 kg |

| Gravitational acceleration | 9.81 m/s² |

| Electromagnetic force coefficient | 6.53 × 10⁻⁵ |

| Coil resistance | 10 Ω |

| Series resistance | 1 Ω |

| Coil inductance | 0.4125 H |

| Nominal air gap | 10 mm |

| Nominal current | Approximately 1.4294 A |

| Nominal voltage | Approximately 15.723 V |

| Default reference position | 10.5 mm |



The physical parameters are consistent with the nominal magnetic levitation model used in the accompanying MATLAB and Simulink project.



\### Numerical Simulation



The nonlinear plant, integral controller state and observer dynamics are integrated using a fixed-step fourth-order Runge–Kutta solver.



The numerical integration time step is 1 ms.



The physical simulation is calculated independently of Unity's graphical frame rate. Unity provides the three-dimensional visualization and interactive user interface.



\## Live Response Visualization



The laboratory displays the position response continuously and provides additional selectable response graphs.



| Signal | Unit |

|---|---|

| Actual air gap | mm |

| Reference air gap | mm |

| Measured air gap | mm |

| Estimated air gap | mm |

| Ball velocity | mm/s |

| Coil current | A |

| Applied voltage | V |

| Magnetic force | N |

| Acceleration | m/s² |

| Tracking error | mm |



Live telemetry also displays peak current, peak voltage and magnetic force.



\## Experimental Scenarios



\### Experiment 01 — Nominal Reference Tracking



1\. Select Pole Placement + I.

2\. Disable position sensor noise.

3\. Disable the constant downward force.

4\. Set the reference position to 10.5 mm.

5\. Reset and run the experiment.

6\. Export the response data.

7\. Repeat using LQI.



This experiment provides a consistent basis for investigating the behavior of both control architectures.



\### Experiment 02 — Measurement Noise



Enable simulated position sensor noise and observe the measured and estimated states.



The Gaussian position noise has a standard deviation of 10 µm.



\### Experiment 03 — Constant Force Disturbance



Enable the constant downward force while the system is operating.



The disturbance magnitude corresponds to 5% of the gravitational force acting on the ball.



Observe the position deviation and subsequent tracking response.



\### Experiment 04 — Transient Force Disturbance



Apply the Force Pulse during an active experiment.



The application introduces a downward force disturbance equivalent to 5% of the ball's weight for 0.2 seconds.



Observe the transient response and return toward the reference position.



\## Simulation Limits



The application implements numerical operating limits to prevent uncontrolled simulation divergence.



| Parameter | Limit |

|---|---:|

| Applied voltage magnitude | 24 V |

| Coil current magnitude | 3 A |

| Minimum permitted air gap | 2 mm |

| Maximum permitted air gap | 40 mm |



The applied voltage is saturated within the specified limits.



The simulation stops if the current or travel limits are exceeded, or if an invalid numerical state is detected.



These are software simulation limits and do not constitute a certified physical safety system.



\## Data Export



Experimental response data can be exported using the \*\*Export Response Data (.csv)\*\* button.



The generated files contain recorded simulation samples, including:



\- Simulation time

\- Actual, reference, measured and estimated position

\- Actual and estimated velocity

\- Actual and estimated current

\- Applied voltage

\- External disturbance force

\- Magnetic force

\- Acceleration

\- Tracking error

\- Active controller



Example output filenames:



```text

Maglev\_PP\_Integral\_YYYYMMDD\_HHMMSS.csv

Maglev\_LQI\_YYYYMMDD\_HHMMSS.csv

```



Files are stored in Unity's `Application.persistentDataPath` directory.



The full export path is reported in the Unity Console.



Exported data can be imported into MATLAB, Python or spreadsheet software for additional analysis.



\## Source Code Structure



```text

07\_Unity\_Virtual\_Lab/

│

├── README.md

├── Assets/

│   ├── MaglevLab.unity

│   ├── MaglevLab.unity.meta

│   ├── MaglevVirtualLab.cs

│   └── MaglevVirtualLab.cs.meta

│

├── Packages/

│   ├── manifest.json

│   └── packages-lock.json

│

└── ProjectSettings/

&#x20;   └── Unity project configuration

```



The main application is implemented in `Assets/MaglevVirtualLab.cs`.



\### Application Components



| Component | Responsibility |

|---|---|

| Physical parameters | Nominal electromechanical system definition |

| Controller implementation | Pole placement and LQI control laws |

| State observer | Estimation of the physical system states |

| Nonlinear dynamics | Mechanical and electrical differential equations |

| RK4 solver | Fixed-step numerical integration |

| Scene initialization | Procedural 3D laboratory generation |

| Visualization | Dynamic system representation |

| User interface | Experiment configuration and interactive controls |

| Response plotting | Live visualization of simulation data |

| CSV export | Experimental data storage |



\## Building the Standalone Application



1\. Open the Unity project.

2\. Navigate to \*\*File → Build Profiles\*\*.

3\. Select Windows as the target platform.

4\. Confirm that `Assets/MaglevLab.unity` is included in the build.

5\. Build the application into a separate output directory.



The complete generated build directory must be preserved, including the executable, application data directory and required runtime files.



Standalone Windows builds may be distributed separately through \[GitHub Releases](https://github.com/tuwyu/Maglev-Control-System/releases) after runtime verification.



\## Relationship to MATLAB and Simulink



The virtual laboratory is a supplementary implementation of the control engineering project.



| MATLAB and Simulink | Unity Virtual Laboratory |

|---|---|

| Mathematical modeling | Interactive system simulation |

| Equilibrium and linearization | Dynamic 3D visualization |

| Controller design | Controller implementation |

| Riccati equation analysis | Interactive controller selection |

| Lyapunov stability verification | Experimental response exploration |

| Formal performance comparison | Adjustable experimental conditions |

| Automated numerical results | Live telemetry and CSV export |



Controller parameters are implemented in C# rather than calculated dynamically by MATLAB during Unity execution.



The mathematical controller design and primary numerical verification remain part of the main MATLAB and Simulink project.



\## Scope and Limitations



\- The application is a simulation-based educational and engineering visualization tool.

\- The physical dynamics are based on the same nominal mathematical model used in the MATLAB project.

\- Measurement noise and external disturbances are simulated.

\- The virtual laboratory does not communicate with physical magnetic levitation hardware.

\- Unity visualization does not constitute independent high-fidelity physical validation.

\- Global nonlinear stability is not established.

\- Quantitative agreement between Unity and MATLAB results requires a separate numerical comparison.

\- Standalone Windows runtime verification is required before distributing a release.



\## Development Environment



| Technology | Purpose |

|---|---|

| Unity | Interactive 3D environment |

| C# | Simulation and application logic |

| RK4 | Numerical integration |

| Unity IMGUI | Interactive laboratory interface |

| Unity Rendering | Procedural 3D visualization |

| CSV | Experimental data interchange |

| MATLAB / Simulink | Original mathematical modeling and control design |

| Git / GitHub | Version control and project distribution |



\## Academic Context



Developed as a supplementary virtual laboratory for an undergraduate Control Systems course project at Muğla Sıtkı Koçman University, Department of Electrical and Electronics Engineering.



AI-assisted programming, debugging and documentation support was used during development and should be disclosed in accordance with the applicable academic requirements.



\---



\*\*Maglev Virtual Laboratory\*\*



Control Engineering · Numerical Simulation · Interactive Visualization

