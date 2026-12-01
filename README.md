# 6-DOF Fixed-Wing Aircraft Flight Dynamics & GNC Simulation (Cessna 172 Class)

A progressive **low-to-high fidelity** nonlinear **6-Degrees-of-Freedom (6-DOF)** fixed-wing aircraft simulation built from first principles in **MATLAB/Simulink** using a Model-Based Design (MBD) workflow.

Starting from a basic point-mass translational model, this repository incrementally upgrades the Cessna 172-class plant into a full flight-control development environment featuring coupled lateral-directional aerodynamics, nonlinear 6-DOF equilibrium trim solvers, altitude-dependent ISA atmospheric lookup tables, first-order actuator dynamics, and real-time 3D visualization via **FlightGear (UDP)**.

---

## Development Roadmap & Repository Structure

The simulation evolves layer by layer across 12 incremental milestones:

| Status | Episode | Model File | Milestone & Engineering Scope |
| :---: | :---: | :--- | :--- |
| ✅ | **Ep 1–2** | `x6DOF_1_2.slx` | **Point-Mass Kinematics & Aerodynamic Forces:** 6-DOF (Euler Angles) equations of motion, Body vs. Earth (NED) frames, airspeed (V), angle of attack (α), sideslip (β), dynamic pressure (q̄), lift (C<sub>L</sub>), and drag (C<sub>D</sub>). |
| ✅ | **Ep 3** | `x6DOF_3.slx` | **Aerodynamic Moments & Gravity DCM:** α saturation limits (±0.35 rad), NED-to-Body gravity projection via Direction Cosine Matrix (DCM), roll/pitch/yaw moments (L, M, N), rate damping (C<sub>lp</sub>, C<sub>mq</sub>, C<sub>nr</sub>), and Phugoid mode verification. |
| ✅ | **Ep 4** | `x6DOF_4.slx` | **Flight Controls & Sideslip Coupling:** Sideslip stability derivatives (C<sub>lβ</sub>, C<sub>nβ</sub>), interactive cockpit dashboard sliders (throttle, δ<sub>e</sub>, δ<sub>a</sub>, δ<sub>r</sub>), and roll-yaw coupling validation. |
| ✅ | **Ep 5** | `x6DOF_5.slx` | **Automatic Elevator Trim:** Pitch moment equilibrium (C<sub>m</sub> = 0) formulation and discrete rate-limited automatic trim motor for hands-off longitudinal flight. |
| ⬜ | **Ep 6** | `x6DOF_6.slx` | **Side Force & Secondary Lateral Derivatives:** Aerodynamic side force (Y via C<sub>Yβ</sub>, C<sub>Yδr</sub>), cross-coupling derivatives (C<sub>lr</sub>, C<sub>np</sub>), arcsin saturation for β, and modular subsystem refactoring. |
| ⬜ | **Ep 7** | `x6DOF_7.slx` | **Dynamic Modes Analysis:** Verification and time-response analysis of longitudinal modes (Short Period, Phugoid) and lateral-directional modes (Roll Subsidence, Dutch Roll, Spiral). |
| ⬜ | **Ep 8** | `x6DOF_8.slx` | **Nonlinear Longitudinal Trim Solver:** Body-axis residual-driven integrator loops directly solving F<sub>x</sub> = 0, F<sub>z</sub> = 0, M = 0 for α<sub>trim</sub>, δ<sub>e,trim</sub>, throttle<sub>trim</sub> and equilibrium states (u<sub>trim</sub>, w<sub>trim</sub>, θ<sub>trim</sub>). |
| ⬜ | **Ep 9** | `x6DOF_9.slx` | **Nonlinear Lateral-Directional Trim Solver:** Full 6-DOF residual loops enforcing F<sub>y</sub> = 0, L = 0, N = 0 for β<sub>trim</sub>, δ<sub>a,trim</sub>, δ<sub>r,trim</sub>, trim error norm verification, and drift-free straight-and-level flight. |
| ⬜ | **Ep 10** | `x6DOF_10.slx` | **ISA Atmosphere (1-D Lookup Table):** Transitioning from constant sea-level density to altitude-dependent ISA density ρ(h) via 1-D lookup tables to compute realistic q̄(h) = ½ ρ(h) V². |
| ⬜ | **Ep 11** | `x6DOF_11.slx` | **Actuator Dynamics & Control Architecture:** First-order servo lag (τ), deflection travel limits, rate limiters, control-bias architecture (trim + pilot input), and Flight Dynamics Output bus preparation. |
| ⬜ | **Ep 12** | `x6DOF_12.slx` | **FlightGear Real-Time Integration (Part 1):** Simulink → UDP (Port `5502`) → FlightGear (`native-fdm`) pipeline streaming live aircraft attitude (φ, θ, ψ) to a Cessna 172P Skyhawk visual model. |

---

## System Architecture & Modeling Progression

- **Equations of Motion:** Rigid-body 6-DOF dynamics solved in the Body Frame using Euler angles (φ, θ, ψ) and NED-to-Body DCM transformations.
- **Aerodynamics & Flight Mechanics:**
  - Primary longitudinal & lateral-directional force/moment buildup (L, D, Y and L<sub>roll</sub>, M<sub>pitch</sub>, N<sub>yaw</sub>)
  - Static stability (C<sub>mα</sub>, C<sub>lβ</sub>, C<sub>nβ</sub>), rate damping (C<sub>lp</sub>, C<sub>mq</sub>, C<sub>nr</sub>), and secondary cross-coupling derivatives (C<sub>lr</sub>, C<sub>np</sub>)
  - Dynamic mode verification: **Short Period**, **Phugoid**, **Roll Subsidence**, **Dutch Roll**, and **Spiral**
- **Trim & Equilibrium Framework:** Evolves from a discrete elevator trim motor to a full 6-DOF nonlinear residual-driven equilibrium solver (F<sub>x</sub>, F<sub>y</sub>, F<sub>z</sub>, L, M, N → 0).
- **Environment & Actuation Fidelity:**
  - Altitude-varying ISA atmospheric density via 1-D Lookup Tables (ρ(h))
  - First-order actuator dynamics with physical position and rate limits
- **Co-Simulation & Visualization:** Real-time attitude streaming over UDP to **FlightGear**, establishing the baseline for closed-loop autopilot design and HIL/SIL workflows.

---

## Prerequisites & Usage

### Requirements
- **MATLAB & Simulink** (R2023a or newer recommended)
- **Aerospace Blockset** (for `6DOF (Euler Angles)` and `FlightGear Preconfigured 6DoF Animation` blocks)
- **FlightGear** (optional, required for Episode 12+ live 3D visualization)

### Running the Simulation
1. Clone or download this repository and open the folder in MATLAB.
2. Open the desired milestone model (e.g., `x6DOF_5.slx` or the latest available `.slx` file).
3. *(Recommended)* Set **Model Settings > Solver > Max step size** to `0.01` for smooth numerical integration and clean scope plots.
4. Click **Run** and use the dashboard sliders (`Throttle`, `del_e`, `del_a`, `del_r`) to inspect Euler angles, body rates (`p, q, r`), trim residuals, and flight dynamic modes.

### FlightGear Live Visualization (Episode 12+)
Launch FlightGear from the MATLAB Command Window listening for Simulink native-FDM UDP packets on port `5502` (adjust the executable path to match your local installation):

```matlab
system('"C:\Program Files\FlightGear 2024.1\bin\fgfs.exe" --airport=KDAB --runway=07L --fdm=null --native-fdm=socket,in,30,,5502,udp');
```

---

---

## References & Technical Literature

The mathematical formulations, coordinate transformations, stability derivative sign conventions, and simulation architecture in this repository are grounded in standard flight mechanics literature and official tool documentation:

1. **Stevens, B. L., Lewis, F. L., & Johnson, E. N.** *Aircraft Control and Simulation: Dynamics, Controls Design, and Autonomous Systems*, 3rd Edition, Wiley. *(6-DOF equations of motion, DCM transformations, nonlinear trim, and simulation framework)*
2. **Nelson, R. C.** *Flight Stability and Automatic Control*, 2nd Edition, McGraw-Hill. *(Longitudinal/lateral-directional stability derivatives and dynamic flight modes)*
3. **Roskam, J.** *Airplane Flight Dynamics and Automatic Flight Controls*, DARcorporation. *(Cessna-class aerodynamic and control derivative conventions)*
4. **MathWorks.** *Aerospace Blockset Documentation — 6DOF (Euler Angles) & FlightGear Interface.*
5. **ISO 2533:1975 / U.S. Standard Atmosphere (1976).** *(International Standard Atmosphere density lookup table reference)*

### Acknowledgments
The incremental Simulink implementation roadmap was developed alongside the [KermitGNC 6-DOF Aircraft Modeling](https://www.youtube.com/playlist?list=PLo29IWoRuQtLBxTyeqhLdJ6kbHU-t5Lom) educational series.
