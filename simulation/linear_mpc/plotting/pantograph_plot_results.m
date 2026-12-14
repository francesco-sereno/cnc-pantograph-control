function pantograph_plot_results(res)
%PANTOGRAPH_PLOT_RESULTS All figures and optional animation.

cfg = res.cfg;
traj = res.traj;
sim = res.sim;
met = res.met;
mpc = sim.mpcConfigUsed;
prm = cfg.prm;
motor = cfg.motorReal;

wsCloud = [];
if isfield(cfg,'workspaceCloud') && isfield(cfg.workspaceCloud,'enabled') && cfg.workspaceCloud.enabled
    try
        wsCloud = pantograph_workspace_cloud(cfg);
    catch ME
        warning('Workspace cloud overlay failed: %s', ME.message);
        wsCloud = [];
    end
end

t = traj.t;
qDes = traj.qDes;
qAct = sim.qAct;
Edes = traj.Edes;
EfkDes = traj.EfkDes;
Eact = met.Eact;

% 1) Cartesian desired, IK reconstruction, actual tracked path
figure('Name','Cartesian path tracking','Color','w');
hold on; grid on; axis equal;
if ~isempty(wsCloud) && isfield(wsCloud,'Eplot') && ~isempty(wsCloud.Eplot)
    hCloud = scatter(wsCloud.Eplot(:,1), wsCloud.Eplot(:,2), cfg.workspaceCloud.markerSize, '.', ...
        'DisplayName','same-mode safe workspace cloud');
    try, hCloud.MarkerEdgeAlpha = 0.16; catch, end
end
plot(Edes(:,1), Edes(:,2), 'LineWidth', 1.8);
plot(EfkDes(:,1), EfkDes(:,2), '--', 'LineWidth', 1.2);
plot(Eact(:,1), Eact(:,2), 'LineWidth', 1.2);
plot(Edes(1,1), Edes(1,2), 'o', 'MarkerSize', 7, 'LineWidth', 1.5);
plot(Edes(end,1), Edes(end,2), 's', 'MarkerSize', 7, 'LineWidth', 1.5);
xlabel('x [m]'); ylabel('y [m]');
title('Cartesian desired path vs FK(q_d) vs FK(q_{actual})');
legend('p_d(t)','FK(q_d)', 'FK(q_{actual})','start','end','Location','best');

% 2) Desired and actual joint angles
figure('Name','Joint reference tracking','Color','w');
tiledlayout(2,1);
nexttile;
plot(t, rad2deg(qDes(:,1)), 'LineWidth', 1.4); hold on; grid on;
plot(t, rad2deg(qAct(:,1)), '--', 'LineWidth', 1.2);
ylabel('\theta_A [deg]'); title('Joint A tracking'); legend('desired','actual','Location','best');
nexttile;
plot(t, rad2deg(qDes(:,2)), 'LineWidth', 1.4); hold on; grid on;
plot(t, rad2deg(qAct(:,2)), '--', 'LineWidth', 1.2);
xlabel('time [s]'); ylabel('\theta_B [deg]'); title('Joint B tracking'); legend('desired','actual','Location','best');

% 3) Joint velocity/acceleration demands
figure('Name','Joint demand diagnostics','Color','w');
tiledlayout(2,1);
nexttile;
plot(t, traj.qDotDes(:,1), 'LineWidth', 1.3); hold on; grid on;
plot(t, traj.qDotDes(:,2), 'LineWidth', 1.3);
if cfg.deriv.plotRawVsSmooth
    plot(t, traj.qDotRaw(:,1), ':', 'LineWidth', 0.8);
    plot(t, traj.qDotRaw(:,2), ':', 'LineWidth', 0.8);
    legend('A smooth','B smooth','A raw','B raw','Location','best');
else
    legend('A','B','Location','best');
end
ylabel('qdot_d [rad/s]'); title('Demanded joint velocities');
nexttile;
plot(t, traj.qDdotDes(:,1), 'LineWidth', 1.3); hold on; grid on;
plot(t, traj.qDdotDes(:,2), 'LineWidth', 1.3);
if cfg.deriv.plotRawVsSmooth
    plot(t, traj.qDdotRaw(:,1), ':', 'LineWidth', 0.8);
    plot(t, traj.qDdotRaw(:,2), ':', 'LineWidth', 0.8);
    legend('A smooth','B smooth','A raw','B raw','Location','best');
else
    legend('A','B','Location','best');
end
xlabel('time [s]'); ylabel('qddot_d [rad/s^2]'); title('Demanded joint accelerations');

% 4) Cartesian error
figure('Name','Cartesian tracking errors','Color','w');
tiledlayout(3,1);
nexttile;
plot(t, 1e3*met.cartErrVec(:,1), 'LineWidth', 1.3); hold on; grid on;
plot(t, 1e3*met.cartErrVec(:,2), 'LineWidth', 1.3);
ylabel('vector error [mm]'); title('Cartesian vector error p_d - p_{actual}'); legend('e_x','e_y','Location','best');
nexttile;
plot(t, 1e3*met.eTangential, 'LineWidth', 1.3); hold on; grid on;
plot(t, 1e3*met.eNormal, 'LineWidth', 1.3);
ylabel('local error [mm]'); title('Tangential timing error and normal/cross-track error');
legend('e_t = e^T t_hat','e_n = e^T n_hat','Location','best');
nexttile;
plot(t, 1e3*met.cartErrNorm, 'LineWidth', 1.3); hold on; grid on;
plot(t, 1e3*abs(met.eNormal), 'LineWidth', 1.3);
plot(t, 1e3*met.contourErrLocal, '--', 'LineWidth', 1.1);
plot(t, 1e3*met.contourErrGlobal, ':', 'LineWidth', 0.9);
xlabel('time [s]'); ylabel('error [mm]'); title('Vector norm vs local/global contour metrics');
legend('||p_d(t)-p(t)||','|normal error|','local point-path','global point-path','Location','best');

% 5) Voltage and saturation
figure('Name','Controller voltage','Color','w');
tiledlayout(3,1);
nexttile;
plot(t, sim.V(:,1), 'LineWidth', 1.3); hold on; grid on;
plot(t, sim.V(:,2), 'LineWidth', 1.3);
yline(motor.Vsat, '--'); yline(-motor.Vsat, '--');
ylabel('V command [V]'); title('Saturated motor voltage command, full actuator scale'); legend('V_A','V_B','sat limits','Location','best');
nexttile;
plot(t, sim.V(:,1), 'LineWidth', 1.3); hold on; grid on;
plot(t, sim.V(:,2), 'LineWidth', 1.3);
ylabel('V command [V]'); title('Saturated motor voltage command, zoomed'); legend('V_A','V_B','Location','best');
zoomMax = max(abs(sim.V(:))); if isfinite(zoomMax) && zoomMax > 0, ylim(1.15*[-zoomMax zoomMax]); end
nexttile;
plot(t, sim.Vfb(:,1), 'LineWidth', 1.1); hold on; grid on;
plot(t, sim.Vff(:,1), '--', 'LineWidth', 1.1);
plot(t, sim.Vfrc(:,1), ':', 'LineWidth', 1.3);
plot(t, sim.Vfb(:,2), 'LineWidth', 1.1);
plot(t, sim.Vff(:,2), '--', 'LineWidth', 1.1);
plot(t, sim.Vfrc(:,2), ':', 'LineWidth', 1.3);
xlabel('time [s]'); ylabel('components [V]'); title('Feedback / feedforward / friction-comp components');
legend('A fb','A ff','A fric comp','B fb','B ff','B fric comp','Location','best');

% 6) Joint-space overlay
jsMap = compute_jointspace_map(prm, cfg.bgGridN, cfg.bgSigmaMinThresh, cfg.bgCondThresh);
figure('Name','Joint-space path overlay','Color','w');
plot_jointspace_overlay(jsMap, qDes, qAct, prm);
title('Desired and actual joint trajectories over feasible / near-singular map');

% 7) Singularity diagnostic
figure('Name','Singularity diagnostic','Color','w');
tiledlayout(3,1);
nexttile;
plot(t, abs(traj.detJ), 'LineWidth', 1.5); hold on; grid on;
yline(prm.singMarginAbs, '--', 'IK singularity margin');
ylabel('|det(J)|');
title('Jacobian proximity along desired IK path');
nexttile;
plot(t, met.jacDes.sigmaMin, 'LineWidth', 1.3); hold on; grid on;
yline(cfg.bgSigmaMinThresh, '--', 'map sigma-min threshold');
ylabel('sigma_{min}(J)');
title('Small singular value diagnostic');
nexttile;
plot(t, abs(met.jacDes.cosCols), 'LineWidth', 1.3); hold on; grid on;
yline(0.97, '--', '|cos columns| = 0.97');
xlabel('time [s]'); ylabel('|cos(J_1,J_2)|');
title('Column alignment / C-E-D style bad-geometry diagnostic');

% 8) MPC readiness diagnostics
if strcmpi(cfg.ctrl.type,'mpc')
    figure('Name','MPC real-time and QP diagnostics','Color','w');
    tiledlayout(4,1);
    nexttile;
    plot(t, 1e3*sim.mpcSolveTime, 'LineWidth', 1.2); hold on; grid on;
    yline(mpc.rtTargetMean_ms, ':', 'mean target');
    yline(mpc.rtTargetP99_ms, '--', 'p99 target');
    yline(mpc.rtTargetMax_ms, '-.', 'max target');
    yline(mpc.rtHardLimit_ms, '-', 'Ts hard limit');
    ylabel('solve time [ms]');
    title('quadprog solve time; NaN at non-MPC-update hold samples');

    nexttile;
    plot(t(sim.mpcDidSolve), sim.mpcExitflag(sim.mpcDidSolve), '.', 'MarkerSize', 8); grid on;
    ylabel('exitflag');
    title('QP exitflag at MPC update instants only; positive is normal success');

    nexttile;
    plot(t(2:end), met.actDiag.dV_sample(:,1), 'LineWidth', 1.2); hold on; grid on;
    plot(t(2:end), met.actDiag.dV_sample(:,2), 'LineWidth', 1.2);
    yline(mpc.dVmax(1), '--'); yline(mpc.dVmin(1), '--');
    ylabel('dV [V/fast sample]');
    title('Input-rate usage on fast grid; for move blocking, jumps occur only at MPC ticks');
    legend('A','B','limits','Location','best');

    nexttile;
    plot(t, abs(sim.V(:,1))/motor.Vsat, 'LineWidth', 1.2); hold on; grid on;
    plot(t, abs(sim.V(:,2))/motor.Vsat, 'LineWidth', 1.2);
    yline(1.0, '--');
    xlabel('time [s]'); ylabel('|V|/V_{sat}');
    title('Voltage authority usage');
    legend('A','B','limit','Location','best');
end

% 9) Reference and geometric safety diagnostics
figure('Name','Reference jump and geometry diagnostics','Color','w');
tiledlayout(4,1);
nexttile;
plot(t(2:end), rad2deg(met.jumpDiag.dqStepNorm), 'LineWidth', 1.2); hold on; grid on;
yline(rad2deg(met.jumpDiag.medianNormJump), '--', 'median');
ylabel('||Delta q_d|| [deg]');
title('IK reference jumps between consecutive samples');
nexttile;
plot(t(2:end), 1e3*met.jumpDiag.dEStepNorm, 'LineWidth', 1.2); grid on;
ylabel('||Delta E_d|| [mm]');
title('Cartesian sample-to-sample step size');
nexttile;
plot(t, met.jacDes.condJ, 'LineWidth', 1.2); hold on; grid on;
yline(cfg.bgCondThresh, '--', 'map cond threshold');
ylabel('cond(J)');
title('Desired-path Jacobian condition number');
nexttile;
plot(t, abs(met.jacDes.cosCols), 'LineWidth', 1.2); hold on; grid on;
yline(0.97, '--');
xlabel('time [s]'); ylabel('|cos columns|');
title('Desired-path Jacobian column alignment');

if cfg.anim.enabled
    animate_pantograph_path(t, qDes, qAct, Edes, Eact, prm, cfg.anim, wsCloud);
end
end

