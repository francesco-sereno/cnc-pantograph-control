# From a drawing to two motor commands

The engineering objective was to keep the tool close to a time-indexed drawing while respecting the limits on drive voltage and joint motion. The two actuated links move a common endpoint. A small angle error can therefore produce different tool displacements at different poses.

```mermaid
flowchart LR
    P[Drawing] --> T[Path timing]
    T --> I[Inverse kinematics]
    I --> C[Controller]
    C -->|Voltages| M[Two drives and linkage]
    M -->|Encoder angles| O[State estimation]
    O --> C
    M -->|Encoder angles| F[Forward kinematics]
    F --> E[Tracking error]
    T -->|Target XY| E
```

The diagram separates the feedback loop from the offline evaluation. The controller box represents alternative designs. The recorded voltages and encoder angles allow their effects to be compared on the same Cartesian axes.

## Identifying the drives

With voltage $u$ and shaft speed $\omega$, we approximate each motor by a first-order response with a transport delay. Integrating the speed gives angular position.

$$
\frac{\Omega(s)}{U(s)}=\frac{K e^{-T_d s}}{1+\tau s},
\qquad \Theta(s)=\frac{\Omega(s)}{s}.
$$

The sweep experiments estimate gain and phase across frequency. A separate square-wave recording tests whether the identified model follows repeated changes in motor direction. The illustration uses the saved motor 0 validation settings of $K=1.696$ rad/s per volt, $\tau=45.6$ ms and $T_d=1.44$ ms.

![Encoder-derived motor speed and simulated speed over the selected square-wave window](figures/motor.png)

The [time-domain script](../identification/Time_validation.m) uses the interval from 6.03 to 10.36 s. It smooths position with a 71-sample Savitzky–Golay window, differentiates it and uses the first speed estimate to initialize the model. The speed RMSE is **0.583 rad/s** on this window. This result belongs to this validation script. The report also evaluates a common nominal model with a different time constant.

## Planning motion

A geometric path specifies where the tool should pass. A timing law determines when it should reach each point. For a minimum-jerk segment with normalized time $r$ between zero and one, the normalized progress is

$$
h(r)=10r^3-15r^4+6r^5.
$$

Velocity and acceleration vanish at both ends. The exact G-code planner splits the polyline at sharp corners so timing can change without rounding the geometry. Inverse kinematics then converts the sampled positions into two joint references. The linear MPC example prepares angle and velocity tables at 2 ms intervals.

For evaluation, the tool lies at the intersection of two circles of radius 127 mm centered at the driven link tips. The [replay](../analysis/reproduce_tracking.m) reconstructs the measured endpoint from both encoder angles and checks it against every recorded Cartesian sample.

## Controller choices

The joint observer uses encoder angles to correct the state prediction. For one motor, the state contains angle and angular speed. The predictor form combines the applied voltage with the measurement residual through a Kalman gain $L_d$.

$$
\hat{x}_{k+1}=A_d\hat{x}_k+B_du_k+L_d(y_k-C_d\hat{x}_k).
$$

The speed estimate lets the feedback law damp motion without directly differentiating quantized encoder readings. The observer tuning balances encoder uncertainty against unmodeled acceleration.

| Design | Mechanism | Engineering trade-off |
|---|---|---|
| LQR | Uses position and estimated speed feedback with a quadratic cost | A fixed gain is inexpensive to evaluate. Persistent load errors can leave an offset. |
| LQI | Designs gains for an augmented state including integrated error | The [recorded commands](../simulink/README.md#joint-feedback) can be explained with a different effective position gain. Integral action in the deployed loop remains unconfirmed. |
| Linear MPC | Optimizes future voltage commands with constraints and reference preview | Move blocking reduces the number of decisions at the cost of less frequent voltage changes. |
| Adaptive MPC | Updates the prediction model from the measured joint configuration | Local models capture changing dynamics and require additional model preparation and tuning. |

### Linear prediction and control effort

The [saved configuration](../simulation/linear_mpc/config/pantograph_default_config.m) predicts 50 samples at 2 ms. Ten blocks of five samples cover the 100 ms horizon. The controller can change voltage every 10 ms. The saved limits are ±2 V with a maximum change of 0.25 V per move. The largest observed increment in the selected Tux recording was 0.25 V.

The controller can penalize displacement perpendicular to the path more strongly than displacement along it. A tangential delay can preserve the drawing shape while increasing the simultaneous tracking error. This is why the results include time histories alongside the path overlay.

### Adaptive prediction

The effective inertia seen by each drive changes as the linkage moves. A local approximation around a stationary pose $q_0$ uses an inertia matrix $M(q_0)$, effective damping $B$ and voltage-to-torque gain $a$.

$$
M(q_0)\,\delta\ddot q+B\,\delta\dot q = a\,\delta u.
$$

The off-diagonal inertia terms couple the motors. The design precomputes **81 local models on a 9 × 9 grid** and interpolates their state-space matrices at the measured joint angles. This avoids deriving a new model from the linkage equations at each sample. Equivalent voltage disturbances represent persistent discrepancies between the predicted and observed motion.

The [adaptive initializer](../adaptive_mpc/init_adaptive_mpc.m) uses a 2 ms sample period, a prediction horizon of 40 samples and a control horizon of 10. It includes an integrating disturbance model. The archived design schedules local models using the measured angles. Its input limits and weights differ from the linear MPC configuration. See the [implementation notes](provenance.md) for the distinction between saved design files and verified experiments.

[Experimental results](experiments.md) · [Project overview](../README.md)
