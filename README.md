# High-Speed Railways Automation using MATLAB

## Overview

This project implements a **high-speed railway automation system** in
MATLAB using two closed-loop control strategies:

1.  **PID Speed Controller**\
2.  **Fuzzy Logic-Based Speed Controller** (lightweight, no toolbox
    required)

The goal is to **automatically control train speed**, ensure safe
acceleration and braking, reduce accidents, and evaluate parking
precision at station stops.\
The system includes a simplified **longitudinal train dynamics model**,
reference speed generation for a full route, and detailed simulation
analysis.

This repository is prepared in a **professional research-friendly
structure**, matching academic coding standards and reproducible
experimentation.

## Features

### ✔ Complete Train Dynamics Simulation

-   Longitudinal model with aerodynamic, rolling, and viscous
    resistance\
-   Forward Euler dynamic integration\
-   Physical constraints (max traction, max braking, speed limits)

### ✔ PID Controller

-   Heuristic tuning\
-   Full implementation of proportional--integral--derivative loop\
-   Suitable for baseline comparison

### ✔ Fuzzy Controller (Rule-Based)

-   Triangular membership functions\
-   9-rule inference table\
-   Lightweight, no Fuzzy Toolbox needed\
-   Produces human-like throttle/brake decisions

### ✔ Automated Route Generator

-   Multi-station route\
-   Acceleration, cruise, deceleration, dwell periods\
-   Adjustable cycle parameters

### ✔ Rich Performance Analysis

-   RMSE speed tracking\
-   Maximum overshoot\
-   Stopping error (parking precision at stations)\
-   Reference vs actual speed plots\
-   Control input visualization\
-   Position tracking plots

## File Structure

    high_speed_rail_automation/
    ├── src/
    │   ├── main.m
    │   ├── trainStep.m
    │   ├── generateSpeedProfile.m
    │   ├── designPIDController.m
    │   ├── simulatePIDControl.m
    │   ├── fuzzySpeedController.m
    │   ├── simulateFuzzyControl.m
    │   ├── evaluatePerformance.m
    │   ├── plotResults.m
    ├── data/
    │   └── README.txt
    ├── results/
    ├── docs/
    │   └── README_project_notes.txt
    └── README.md

## How to Run

### 1. Clone the Repository

``` bash
git clone https://github.com/mobinyousefi-cs/high_speed_rail_automation.git
cd high_speed_rail_automation
```

### 2. Open MATLAB and Add Path

``` matlab
addpath(genpath('src'));
```

### 3. Run the Main Simulation

``` matlab
main
```

## Output

After running, the system generates:

-   Speed tracking plots\
-   Control force (traction/braking) timeline\
-   Position tracking\
-   Station stop accuracy evaluations\
-   PID vs Fuzzy comparative metrics in the MATLAB command window

If `simConfig.saveResults = true`, results are stored in the `results/`
directory.

## Tuning & Extension

### Possible Extensions

-   PSO / GA optimization for PID gains\
-   Nonlinear dynamics / rail slope and curvature\
-   Safe braking curves\
-   Multi-train scheduling and collision avoidance\
-   AI-based controller tuning\
-   Integration with real railway datasets

### Adjust Speed Profile

Modify timing in:

    generateSpeedProfile.m

### Tune PID

Edit:

    designPIDController.m

### Modify Fuzzy Rules

Open:

    fuzzySpeedController.m

## Requirements

-   MATLAB R2018+\
-   No external toolbox required\
-   Fully portable & lightweight

## License

MIT License

## Author

**Mobin Yousefi**\
GitHub: https://github.com/mobinyousefi-cs
