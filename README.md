# Two-Stage Ballistic Missile Trajectory & Exo-Atmospheric Interception Simulation

`MATLAB` `ode45` `Flight Mechanics` `Rocket Propulsion` `Thermochemistry`

## Overview
Developed a comprehensive numerical simulation in MATLAB (`ode45`) modeling the full flight dynamics of a two-stage solid-propellant ballistic missile (Sejil-2) and an exo-atmospheric interceptor (Arrow-3 concept). The simulation incorporates varying atmospheric density (ISA model), Mach-dependent aerodynamic drag coefficients, active pitch-over steering (TVC), and stage separation dynamics, achieving a validated range of ~2,083 km and an apogee of ~191 km. Additionally, conducted thermochemical propellant optimization (HTPB, AP, and Aluminum concentrations) to maximize Specific Impulse ($I_{sp}$) and characteristic velocity ($C^*$), and modeled the interceptor’s internal ballistics with a progressive burn-rate profile to evaluate high-altitude interception kinematics.

## Key Simulation Results
| Parameter | Simulated Value | Notes |
| :--- | :--- | :--- |
| **Launch Angle** | 87.0° | Active pitch-over (TVC) in Stage 1 |
| **Max Altitude (Apogee)** | 191.28 km | Crosses the Kármán line (100 km) |
| **Total Range** | 2,083.24 km | Matches operational MRBM envelope |
| **Impact Speed** | 2,347 m/s (Mach 7.8) | Atmospheric re-entry deceleration |
| **Optimal Propellant Mix** | 12% HTPB / 25% Al / 63% AP | Peak $I_{sp} = 263.2\text{ s}$, $C^* = 1591.7\text{ m/s}$ |
| **Interception Altitude** | ~95 km | Open-loop miss distance: 22.48 km |

## Repository Contents
* `successful.m` – Two-stage Sejil-2 ballistic missile flight dynamics, stage separation, and atmospheric re-entry simulation
* `interceptor.m` – Interceptor internal ballistics (progressive burn profile) and motor performance modeling
* `interception.m` – Coupled target-interceptor kinematics and exo-atmospheric interception scenario
* `פרויקט הנעה רקטית.pdf` – Full engineering report, thermochemical propellant optimization, and trajectory plots
