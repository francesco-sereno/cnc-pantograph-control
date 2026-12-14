# Experimental tracking results

Seven recordings from 5 June 2026 cover two drawings. Each row represents one complete run. The [trial manifest](../data/tracking/trials.csv) links the team report tables to filenames, sample counts and SHA-256 hashes. The LQR and LQI filenames use the labels LQG and LQGI because their feedback uses estimated states.

## How error was measured

Every 2 ms, the log records a reference point and the tool position reconstructed from joint angles. For sample $k$, the Cartesian distance in millimetres is

$$
e_k=\sqrt{(x_k-x_k^*)^2+(y_k-y_k^*)^2},
\qquad e_{\mathrm{RMS}}=\sqrt{\frac{1}{N}\sum_{k=1}^{N}e_k^2}.
$$

The asterisk denotes the simultaneous reference. No time alignment or nearest-point matching is applied. P95 is the 95th percentile of the distances. All rows include the initial approach and the final hold.

| Report table | Drawing | Controller | RMS (mm) | P95 (mm) | Peak (mm) | Final hold (s) |
|---:|---|---|---:|---:|---:|---:|
| 4 | Peace | LQR | 1.499 | 2.247 | 2.635 | 9.618 |
| 5 | Tux | LQR | 2.108 | 3.329 | 3.969 | 5.694 |
| 6 | Peace | LQI | 1.195 | 1.720 | 2.021 | 5.918 |
| 7 | Tux | LQI | 1.560 | 2.543 | 3.159 | 9.780 |
| 8 | Tux | Linear MPC | 0.582 | 0.888 | 1.358 | 3.542 |
| 9 | Peace | Adaptive MPC | 0.133 | 0.250 | 0.649 | 2.878 |
| 10 | Tux | Adaptive MPC | 0.243 | 0.495 | 1.224 | 6.352 |

The trials labelled LQI recorded about 20% lower RMS on Peace and 26% lower RMS on Tux relative to LQR. The [command replay](../simulink/README.md#joint-feedback) cannot attribute this difference to integral action. Adaptive MPC gave the lowest RMS on both drawings. The selected recordings contain no linear MPC trial on Peace, so the four-way comparison uses Tux.

## Tracking accuracy and command effort

![Tux Cartesian error and motor A voltage over time for linear and adaptive MPC](figures/tux.png)

The dashed vertical line marks the last reference change at 31.980 s. The traces end at their actual recording times. Motor A reached 5.040 V in absolute value under adaptive MPC and 0.864 V under linear MPC. The smaller tracking error came with a larger peak command on this axis. Voltage peaks alone cannot establish energy consumption.

### Checking the effect of unequal hold times

A longer interval near the final target can lower the full-record RMS. As an additional check, compare only the shared approach and drawing interval through 31.980 s. Over these 15,991 samples the linear and adaptive RMS values are **0.612 mm** and **0.258 mm**. This supplementary calculation preserves the controller ordering.

```matlab
setup
[s, trials] = reproduce_tracking();
linear = trials(s.ReportTable == 8);
adaptive = trials(s.ReportTable == 10);
n = find(linear.time_s <= s.LastChange_s(s.ReportTable == 8), 1, 'last');
assert(n == 15991)
assert(max(abs(linear.reference_mm(:,1:n) - adaptive.reference_mm(:,1:n)), [], 'all') < 1e-8)
errors = [linear.error_mm(1:n); adaptive.error_mm(1:n)];
disp(sqrt(mean(errors.^2, 2)))
```

The two trials still differ in tuning and disturbance compensation. A controlled comparison of scheduling would require repeated trials with the remaining settings held fixed.

## Regenerating the figures

Run the following from the repository root in MATLAB R2025b with Control System Toolbox for the motor simulation.

```matlab
setup
make_tux_comparison()
make_report_figures()
```

The [README figure](../analysis/make_tux_comparison.m) uses the measured AMPC path from 2.000 to 31.980 s and full-record RMS values from Tables 5, 7, 8 and 10. It writes `tux-comparison.png`. The [other plots](../analysis/make_report_figures.m) are `peace.png`, `tux.png` and `motor.png`. Both functions write to `results/figures/`. The documentation keeps separate copies in `docs/figures/` so running the scripts leaves the published plots unchanged.

[Engineering guide](engineering.md) · [Data and implementation](provenance.md) · [Project overview](../README.md)
