# 🏎️ WM-Drift · World-Model-Guided Drifting for Dynamic Leader Following in Four-Wheel Independently Driven Electric Vehicles

<p align="center">
  <a href="#carsim-demonstrations"><img alt="Simulation · CarSim 2022.1" src="https://img.shields.io/badge/Simulation-CarSim_2022.1-2563EB?style=flat-square"></a>
  <a href="#run-the-matlab-demo"><img alt="Code · MATLAB" src="https://img.shields.io/badge/Code-MATLAB-E65B20?style=flat-square"></a>
  <a href="#framework"><img alt="Drivetrain · 4WID" src="https://img.shields.io/badge/Drivetrain-4WID-6D44BD?style=flat-square"></a>
  <a href="LICENSE"><img alt="License · MIT" src="https://img.shields.io/badge/License-MIT-238636?style=flat-square"></a>
</p>

> **TL;DR** &nbsp; WM-PRTA uses a world model and independent wheel torques to sustain drifting while following a moving leader, orbiting it, and responding to sudden braking.

This repository includes a closed-loop MATLAB implementation of **world-model-based predictive reference and torque allocation (WM-PRTA)**, a synchronized real-vehicle replay, four CarSim demonstrations, and the [manuscript appendix figures](#appendix-figures).

## Real-vehicle experiment

A 1:7-scale Tianbot followed a variable-speed **virtual leader** on a figure-eight course. The leader state came from a software-generated reference and required no real-time perception of a lead vehicle. Onboard sensing supplied the Tianbot's own state estimate.

The 20-second replay aligns trackside footage with the logged Tianbot pose, the offline-reconstructed virtual-leader trajectory, and the speed, sideslip, and center-distance traces.

![Synchronized Tianbot trackside footage and logged trajectory replay for the complete figure-eight trial](assets/videos/real-vehicle-figure-eight-synchronized.webp)

[Synchronized MP4](assets/videos/real-vehicle-figure-eight-synchronized.mp4) · [Original camera MP4](assets/videos/real-vehicle-figure-eight-original.mp4) · [Trial data and synchronization notes](data/real-vehicle/README.md)

## CarSim demonstrations

The orange car is the leader. The blue car uses WM-PRTA. Each animation shows the full run at 2× simulation speed, with synchronized speed, yaw rate, sideslip, and four-wheel torque traces.

### S1 · Constant-speed figure-eight

![Full CarSim run of constant-speed figure-eight following](assets/videos/s1-constant-speed-figure-eight.webp)

[Original MP4 · 0:44](assets/videos/s1-constant-speed-figure-eight-telemetry-2x.mp4)

### S2 · Variable-speed figure-eight

![Full CarSim run of variable-speed figure-eight following](assets/videos/s2-variable-speed-figure-eight.webp)

[Original MP4 · 1:10](assets/videos/s2-variable-speed-figure-eight-telemetry-2x.mp4)

### S3 · Moving-center drift orbit

![Full CarSim run of drifting around a moving leader](assets/videos/s3-moving-center-orbit.webp)

[Original MP4 · 0:20](assets/videos/s3-moving-center-orbit-telemetry-2x.mp4)

### S4 · Emergency transition to a reverse orbit

![Full CarSim run of the emergency transition into a reverse orbit](assets/videos/s4-emergency-follow-to-orbit.webp)

[Original MP4 · 0:26](assets/videos/s4-emergency-follow-to-orbit-telemetry-2x.mp4)

## Framework

WM-PRTA combines a task-space world model with online residual bias adaptation, a geometric speed and course coordinator, and a combined-slip allocator that commands the four wheel torques independently. The project evaluates the controller in MATLAB–CarSim co-simulation and on a 1:7-scale four-wheel independently driven vehicle.

![WM-PRTA architecture from task-state construction through world-model prediction to four-wheel torque allocation](assets/figures/framework.png)

## Run the MATLAB demo

The initial release includes a closed-loop, constant-speed figure-eight demo with a planar vehicle model, the fitted world model, and the combined-slip torque allocator. It runs in MATLAB with Optimization Toolbox and requires no CarSim installation. Tested with MATLAB R2023b.

Clone the repository with `git clone https://github.com/zhaosheng1105/WM-Drift.git`. Open the repository root in MATLAB and run:

```matlab
addpath('matlab');
[samples, metrics] = wm_drift_demo();
```

The demo writes the trajectory and tracking metrics as CSV and MAT files and saves a trajectory and sideslip plot in `results/figure-eight/`. To run a 12-second check, use `wm_drift_demo('results/quick-check', 12)`.

## Selected CarSim results

The manuscript evaluates variable-speed following and moving-center orbiting across low and high road friction (μ = 0.32 and 0.64). The plots below show the spacing and radius responses from the benchmark runs. The videos above illustrate the four maneuvers using individually configured CarSim replays.

**S2 · Spacing error and sideslip**

![Variable-speed figure-eight spacing error and WM-PRTA sideslip at both friction levels](assets/figures/s2-spacing.png)

**S3 · Orbit radius error and sideslip**

![Moving-center orbit radius error and sideslip at both friction levels](assets/figures/s3-radius.png)

## Appendix figures

Figures 11–13 from Appendices A–C of the manuscript. Each figure includes the original vector PDF for viewing labels and equations at full resolution.

### A · Zero-steer 4WID vehicle and actuator dynamics

![Planar double-track vehicle model, wheel and motor dynamics, and combined-slip tire curves](assets/figures/appendix/vehicle-dynamics.png)

The panels show the fixed-steering double-track model, wheel and motor torque dynamics, and CarSim-calibrated front-tire combined-slip curves at a slip angle of −14° and road friction coefficients of 0.32 and 0.64. [Vector PDF](assets/figures/appendix/vehicle-dynamics.pdf)

### B · Equilibrium and tangent spaces for differential-torque drifting

![Steady-state drift equilibria and reachable state derivatives for zero-steer 4WID and front-steer RWD](assets/figures/appendix/differential-torque-drifting.png)

Panel (a) compares steady-state drift equilibria for zero-steer four-wheel independent drive, front-steer rear-wheel drive, and rear-wheel drive with rear torque vectoring. Panels (b) and (c) show how front-axle longitudinal force and direct yaw moment expand the reachable speed, sideslip, and yaw-rate derivatives at the illustrated drift state. [Vector PDF](assets/figures/appendix/differential-torque-drifting.pdf)

### C · World-model predictor learning curves

<img src="assets/figures/appendix/predictor-learning-curve.png" width="680" alt="Training and held-out validation error for 0.55-second spacing and cross-track error-change predictions">

Training and held-out validation RMSEs for 0.55 s spacing and cross-track error-change predictions, plotted against the fraction of training pairs retained per trajectory. [Vector PDF](assets/figures/appendix/predictor-learning-curve.pdf)

## License

The MATLAB source is released under the [MIT License](LICENSE).
