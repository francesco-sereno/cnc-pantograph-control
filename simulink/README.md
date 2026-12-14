# Simulink models

The three files ending in `_lab` contain hardware interfaces and use QUARC external mode at 2 ms. Treat them as laboratory design records. The offline checks do not start these diagrams. The repository does not include QUARC libraries, drivers, deployment files or a verified target workspace.

| Model | Saved format | Purpose and workspace dependencies |
|---|---|---|
| [joint_state_feedback_lab.slx](joint_state_feedback_lab.slx) | R2025b | Two joint feedback loops, state observers and reference tables `Q_array` and `Q_dot_array`. See the gain comparison below. |
| [linear_mpc_lab.slx](linear_mpc_lab.slx) | R2024b | Laboratory MPC with embedded quadratic optimization. The `TRAJ_TRACKING_MPC_CONFIG` family prepares the `slx` workspace structure and observer matrices. |
| [adaptive_mpc_lab.mdl](adaptive_mpc_lab.mdl) | R2024b | Scheduled prediction with `sysArray`, `mpc_obj` and `Q_array`. See [adaptive design files](../adaptive_mpc/). Requires Model Predictive Control Toolbox. |
| [linear_mpc_desktop.slx](linear_mpc_desktop.slx) | R2024b | Normal-mode simulation with a motor model. Includes a separate [XY display adapter](desktop/multiple_xy_graph.m). |

The controller diagrams retain the archived blocks and connections. File names have changed and personal author fields were cleared. A release label records the saved format. Offline checks used MATLAB R2025b.

## Joint feedback

The report labels the trials LQR and LQI. The recovered regulator variants share identical motor feedback subsystems. Both use the position error and estimated velocity. Their discrete integrators advance the trajectory index. Neither regulator connects an accumulated tracking error or reads `k_int_0` or `k_int_1`. The two additional continuous integrators in the alternative archive belong to the simulated plant.

We compared each recorded command against the observer-based law below. Here $u$ uses the observer input polarity, opposite to the logged voltage. Angles are in radians.

$$
u_k = K_p (r_k - \hat{\theta}_k) - K_v \hat{\omega}_k
$$

| Trial label | Logged position gain | Effective position gain | Velocity gain |
|---|---:|---:|---:|
| LQR | 52.965321 | 52.965321 | 1.989346 |
| LQI | 57.966403 | 60.003487 | 1.577784 |

- The LQR recordings match the gains from [LQG_CONFIG](../joint_control/lqg/LQG_CONFIG.m). The separate [LQR_CONFIG](../joint_control/LQR_CONFIG.m) uses different plant parameters.
- [LQI_CONFIG](../joint_control/lqi/LQI_CONFIG.m) indexes a 2 × 3 gain matrix linearly. Its third scalar, labelled `k_int`, is 2.037084. Adding it to the logged position gain reproduces the Tux commands to numerical precision. Using the logged position gain alone leaves up to 0.0471 V unexplained.
- On both axes, the effective law matches both complete LQR recordings and the complete LQI Tux recording within 6 × 10⁻¹⁴ V. For LQI Peace the initial observer reconstruction differs. The maximum discrepancy over the entire record is 3.26 V. From 1 s onward it is below 3 × 10⁻¹⁴ V. The report statistics still include the complete record.

The evidence supports one feedback structure with different effective gains. It cannot identify the exact wiring used in the lab. Simply swapping configuration scripts would leave the third scalar unused in the saved diagram. No separate LQI diagram was recovered or synthesized.

The saved laboratory diagram is an incomplete deployment snapshot. In each regulator the desired-speed input ends in a dangling line and the second input of the speed subtraction block has no source. The observer blocks expect motor-specific names such as `Ad0` and `Ad1`, while the LQI script exports a common `Ad`. These connections and names have been preserved. The numerical check below is independent of diagram compilation.

To reproduce the [command check](../analysis/verify_joint_feedback.m) from the repository root, use MATLAB with Control System Toolbox. The check propagates the observer with recorded measurements and inputs. It does not simulate the physical plant.

```matlab
setup
verify_joint_feedback()
```

## Desktop MPC simulation

Start at the repository root with MATLAB, Simulink, Control System Toolbox and Optimization Toolbox. This example uses the letter R. The stop time covers the full reference.

```matlab
root = setup();
addpath(fullfile(root,'simulink','desktop'))
addpath(fullfile(root,'simulink'))
TRAJ_TRACKING_MPC_CONFIG
number_of_trajectories = 2;
axis_limits = [0 25 0 25];
result = sim('linear_mpc_desktop','SimulationMode','normal', ...
    'StopTime',num2str(slx.ref.T_total),'ReturnWorkspaceOutputs','on');
```

The renamed desktop model matched the archived desktop simulation at all 9,238 measured XY samples. All 1,848 solver status values were 1. The desktop plant differs from the modular MATLAB simulation. See [verification scope](../docs/provenance.md#verification-scope).

[Project overview](../README.md) · [Experimental results](../docs/experiments.md)
