# Implementation and data notes

## Report replay

The team report defines the experiment selection. [trials.csv](../data/tracking/trials.csv) records the filename, SHA-256, shape and report table for each June 5 recording. All selected MAT files are exact copies. The LQG and LQGI filenames identify the estimated-state implementations called LQR and LQI in the trajectory tables.

The variable `data` has 13 or 21 rows. Row 1 is time in seconds. Rows 2 and 6 give voltages. Rows 3–4 and 7–8 give commanded and measured joint positions in degrees. Rows 5 and 9 contain estimated rates. Rows 10–11 and 12–13 are reference and measured FK coordinates in cm. The 21-row records append eight constant gain channels. The Cartesian error is the Euclidean norm of the simultaneous XY differences in mm. Each sample has equal weight. The 95th percentile uses midpoint plotting positions.

The Table 6 replay uses the Peace recording saved on June 13 that matches the report. All samples are included unchanged.

## Workflow boundaries

Start with `setup` in a fresh MATLAB session. Historical scripts can clear variables, close figures or populate the base workspace. Run each design separately. The following commands have distinct purposes.

- `motorIndex = 0; Model_identification` selects the motor 0 sweep. Set the index to 1 for the other motor. `Time_validation` uses the recorded motor 0 square wave. Theoretical_model uses its own identified_inertia helper. The AMPC generator retains its distinct inertia formula.
- `LQG_CONFIG` computes the single-motor regulator with reference scaling. `LQI_CONFIG` retains the trajectory design's original linear indexing of a two-row gain matrix. [Joint feedback verification](../simulink/README.md#joint-feedback) explains how the gain values relate to measured voltages.
- `cfg = pantograph_default_config(); ref = slx_prepare_reference_tables(cfg);` builds the letter R example offline. The MATLAB simulation entry point is `run_pantograph_modular`. The two TRAJ_TRACKING initializers populate the workspace and do not load a model.
- To use a local drawing, set `gcodeFile` to an absolute path for `plan_gcode_20s`, `plan_gcode_35s` or `TRAJ_TRACKING_MPC_CONFIG_GCODE_EXACT`. The 20 s default is preserved. To reconstruct the predictive trials from the original Tux input, use the code below. It explicitly selects the inferred duration. The replay does not depend on this input.
- `generate_lpv_models` creates the 9 × 9 scheduled bank at 2 ms. The two manipulated input columns retain the saved 0.8 scale relative to the disturbance channels. The report describes equal channels. The deployed scale remains unknown. `init_adaptive_mpc` uses a separate two-input bus template and a nominal four-input controller with a 400/s disturbance model. Validate the bus contract before connecting an external model.
- The historical inspection scripts have separate plotting conventions and diagnostic thresholds. Use `reproduce_tracking` for the published metrics. The POLIMI logo path requires optional material outside this repository.

```matlab
cfg = pantograph_default_config();
cfg.path.type = 'gcode_exact';
cfg.path.gcode.filename = gcodeFile;
cfg.path.gcode.T_draw = 30;
[E, info] = make_gcode_exact_trajectory(cfg);
[q, valid] = process_trajectory_to_joint_space(E, cfg.qHome(:));
```

The design code uses Control System Toolbox, Optimization Toolbox for quadprog, Symbolic Math Toolbox for derivations, and Simulink and Model Predictive Control Toolbox for adaptive initialization. Some diagnostics also use Signal Processing Toolbox and Statistics and Machine Learning Toolbox. Symbolic exports and generated MAT arrays go to `results/generated`, outside the MATLAB search path. The laboratory diagrams depend on Quanser QUARC. Only the desktop diagram is intended for offline simulation.

## Verification scope

The R2025b tests used a separate copy with a clean MATLAB path. All 63 statistics from seven recordings agreed with the report to three decimals. The default letter R covers 9,238 samples over 18.474 s. The table gives raw sample RMS errors from the MATLAB closed-loop simulations. These values apply to the saved simulation settings only.

| Controller | Simulated RMS (mm) |
|---|---:|
| Linear MPC | 1.425188 |
| State feedback | 5.693771 |
| PIV | 3.555624 |

All 1,848 MPC solves returned positive exit flags. The regression test allows 0.0001 mm deviation from the R2025b RMS to accommodate numerical differences. A separate archived Simulink desktop model uses different motor dynamics and produced a different response. The final laboratory tuning and real-time performance remain unverified.

The adaptive initialization and one nominal adaptive move ran offline. A full closed-loop adaptive simulation and the original real-time target remain unverified.

## Selecting settings

The report defines the published values. For settings absent from it, we used the most recently modified available configuration for each design. The linear MPC code comes from the June 5 snapshot. The adaptive initializer is dated June 11 and the integral controller configuration June 13. A later save date cannot identify the exact code running during the June 5 trials.

[Engineering guide](engineering.md) · [Experimental results](experiments.md) · [Project overview](../README.md)
