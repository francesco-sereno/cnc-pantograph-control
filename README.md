# CNC pantograph control

How accurately can a two-axis robot follow a drawing at a prescribed speed? We compared four feedback controllers on a five-bar pantograph driven by two Quanser SRV02 motors. On the Tux drawing, adaptive model predictive control (MPC) recorded **0.243 mm RMS tracking error** over the full trial.

![Tux traced by the pantograph under adaptive MPC and a comparison of Cartesian RMS error for LQR, LQI, MPC and AMPC](docs/figures/tux-comparison.png)

The left panel traces the measured tool position during the drawing. The bars compare the full recordings, including the initial approach and final hold. Lower values indicate closer tracking.

## Replay the experiments

Open the repository root in MATLAB with the JVM enabled. The replay uses the included measurements and runs without Simulink, external drawings or hardware. Tested in R2025b.

```matlab
setup
[summary, trials] = reproduce_tracking();
disp(summary)
```

- `verify_offline(false)` checks all 63 statistics against Tables 4–10 of the team report.
- `verify_offline()` also simulates linear MPC on the letter R. This requires Control System Toolbox and Optimization Toolbox.
- [Experimental results](docs/experiments.md) explains the metrics, shows the voltage commands and gives the figure reproduction steps.

## What changed on Tux?

| Controller | RMS (mm) | 95th percentile (mm) | Peak (mm) | Drawing time (s) |
|---|---:|---:|---:|---:|
| Linear quadratic regulator (LQR) | 2.108 | 3.329 | 3.969 | 35 |
| LQR with integral action (LQI) | 1.560 | 2.543 | 3.159 | 35 |
| Linear MPC | 0.582 | 0.888 | 1.358 | 30 |
| Adaptive MPC | 0.243 | 0.495 | 1.224 | 30 |

The two MPC trials followed the same sampled reference through the end of the shorter recording. Adaptive MPC reduced the recorded RMS by **58%** relative to linear MPC, while the peak fell by only **10%**. The largest excursions persisted even as typical errors fell. The runs used different tuning, disturbance compensation and final hold durations. These trials cannot isolate the contribution of model scheduling.

## From drawing to motor voltage

<p align="center">
  <img src="docs/figures/cnc.png" width="650" alt="Quanser CNC pantograph with two rotary drives connected by a five-bar linkage">
</p>

The two drives rotate the outer links. The inner links meet at the tool point marked **2** in the photograph.

The planner converts a geometric path or G-code into timed joint references. Encoders measure both motor angles. Feedback combines those measurements with estimated motion to command the drives every control cycle. Forward kinematics reconstructs the tool position for evaluation.

Read the [engineering guide](docs/engineering.md) for the architecture, identification and controller design. The [implementation notes](docs/provenance.md) cover data channels, optional toolboxes and simulation checks.

## Code map

| Directory | Role |
|---|---|
| `data/`, `analysis/` | Selected measurements, report replay and historical diagnostic scripts |
| `identification/`, `modeling/` | Motor identification, validation, symbolic kinematics and inertia |
| `joint_control/` | PV, pole placement, observer, LQR, LQG and LQI designs |
| `planning/` | Geometric paths, G-code processing, timing and inverse kinematics |
| `simulation/linear_mpc/` | Modular MATLAB simulation and Simulink reference preparation |
| `adaptive_mpc/` | Local plant generation and adaptive MPC initialization |
| [simulink/](simulink/README.md) | Joint feedback, linear MPC and adaptive MPC laboratory diagrams plus a separate desktop MPC simulation |


## Scope and credits

The seven recordings support offline analysis. The [model guide](simulink/README.md) distinguishes the desktop simulation from the three QUARC laboratory diagrams. It also explains why the LQR and LQI trials share a joint feedback entry. The final deployed diagrams and real-time performance remain unverified. QUARC software and the original G-code are excluded.

This was a four-student MSc team project in Automation and Control Engineering at **Politecnico di Milano**, developed for the Automation and Control Laboratory in 2025–26. We thank the laboratory teaching staff for their support.
