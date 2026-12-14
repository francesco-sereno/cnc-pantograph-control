# Trajectory tracking on a 2-DOF CNC pantograph

We programmed a two-motor Quanser robot to trace drawings at a prescribed speed and tested four controllers on hardware. On the Tux drawing, **adaptive model predictive control (MPC) reduced RMS tracking error by 58%** compared with linear MPC, from **0.582 mm to 0.243 mm**.

![Tux traced by the pantograph under adaptive MPC and a comparison of Cartesian RMS error for LQR, LQI, MPC and AMPC](docs/figures/tux-comparison.png)

*Left: tool position reconstructed from joint encoders during drawing. Right: Cartesian tracking error over each full recording, including approach and final hold.*

[Experimental results](docs/experiments.md) · [Control design](docs/engineering.md) · [Replay in MATLAB](#replay-in-matlab) · [Simulink models](simulink/README.md)


## How the robot follows a drawing

Two Quanser SRV02 motors move a five-bar linkage. The links meet at the tool point marked **2** below. As the arms move, the same joint-angle error can produce different errors at the tip.

<p align="center">
  <img src="docs/figures/cnc.png" width="650" alt="Quanser CNC pantograph with two rotary drives connected by a five-bar linkage">
</p>

We converted paths and G-code into timed joint references, identified the motor dynamics and used encoder feedback to control the drives. Linear MPC uses fixed motor models. Adaptive MPC updates its predictions with the measured joint configuration to account for changing inertia and coupling.

## Hardware results on Tux

Each row represents one trial. We compared the reconstructed tool position with the target at the same instant, so a robot that follows the right curve late still incurs tracking error.

| Controller | RMS (mm) | 95th percentile (mm) | Peak (mm) | Drawing time (s) |
| --- | ---: | ---: | ---: | ---: |
| Linear quadratic regulator (LQR) | 2.108 | 3.329 | 3.969 | 35 |
| LQR with integral action (LQI) | 1.560 | 2.543 | 3.159 | 35 |
| Linear MPC | 0.582 | 0.888 | 1.358 | 30 |
| Adaptive MPC | **0.243** | **0.495** | **1.224** | 30 |

**Does the difference in final hold time explain the result?** Both MPC runs followed the same reference through 31.980 s. Restricting the comparison to that shared interval gives 0.612 mm RMS for linear MPC and 0.258 mm for adaptive MPC, still a 58% reduction.

**What did we trade for accuracy?** Peak error fell by only 10%, and the peak absolute voltage command on motor A rose from 0.864 V to 5.040 V. The runs also differed in tuning and disturbance compensation, so the comparison cannot isolate the effect of updating the model alone.

## Replay in MATLAB

Recompute the tracking metrics from seven included recordings. The replay requires MATLAB with the JVM enabled and runs without Simulink, hardware or external drawings. Tested in R2025b.

From the repository root in a fresh MATLAB session, run

```matlab
setup
[summary, trials] = reproduce_tracking();
disp(summary)
verify_offline(false)
```

The check compares 63 statistics with Tables 4–10 of the team report. For an additional linear MPC simulation on the letter R, run `verify_offline()` with Control System Toolbox and Optimization Toolbox installed.

<details>
<summary>Explore the code and laboratory models</summary>

| Directory | Contents |
| --- | --- |
| [data](data/) · [analysis](analysis/) | Experimental recordings, replay and diagnostic scripts |
| [identification](identification/) · [modeling](modeling/) | Motor identification, validation, kinematics and inertia |
| [joint_control](joint_control/) | Joint controllers and observers |
| [planning](planning/) | Paths, G-code, timing and inverse kinematics |
| [simulation/linear_mpc](simulation/linear_mpc/) | MATLAB simulation and Simulink reference preparation |
| [adaptive_mpc](adaptive_mpc/) | Local plant generation and adaptive MPC initialization |
| [simulink](simulink/README.md) | Three laboratory diagrams and one desktop simulation |

The laboratory diagrams document the designs. Offline checks do not verify the exact deployed versions or real-time performance. QUARC software and the original G-code are excluded. The [model guide](simulink/README.md) explains the shared joint feedback diagram for the LQR and LQI trials. See [implementation notes](docs/provenance.md) for data channels and dependencies.

</details>

## Team
Francesco Urbano Sereno - Muhammet Emre Eren - Luca Tufano - Matteo Albini

Four-student MSc project for the Automation and Control Laboratory at Politecnico di Milano, 2025–26. We thank the laboratory teaching staff for their support.

## My contribution
As part of a team, I was responsible for the complete implementation of the **adaptive model predictive controller**, from the derivation of the configuration-dependent inertia matrix to the development of the prediction model.

My individual contributions included:
- Experimental identification of both DC servomotors.
- Design and implementation of the Kalman filter.
- Derivation of the configuration-dependent inertia matrix of the five-bar mechanism.
- Development and implementation of the adaptive MPC controller using an LPV prediction model.
I also contributed to experimental model validation, PV controller design and LQI control.