function slx_plot_path_and_timing_logs(EdesLog, EactLog, solveMsLog, buildMsLog, statusLog)
%SLX_PLOT_PATH_AND_TIMING_LOGS Quick plots after desktop/QUARC Simulink run.
%
% Accepts either numeric arrays or timeseries/logsout Values.Data arrays.

Edes = local_data(EdesLog);
Eact = local_data(EactLog);
solveMs = local_data(solveMsLog);
buildMs = local_data(buildMsLog);
status = local_data(statusLog);

if size(Edes,2) ~= 2 && size(Edes,1) == 2, Edes = Edes.'; end
if size(Eact,2) ~= 2 && size(Eact,1) == 2, Eact = Eact.'; end

figure('Name','Simulink MPC Cartesian path overlay'); hold on; grid on; axis equal;
plot(Edes(:,1), Edes(:,2), 'LineWidth', 1.4);
plot(Eact(:,1), Eact(:,2), 'LineWidth', 1.4);
legend('desired','actual','Location','best');
xlabel('E_x [m]'); ylabel('E_y [m]');

figure('Name','Simulink MPC execution timing'); grid on; hold on;
plot(solveMs(:), 'LineWidth', 1.1);
plot(buildMs(:), 'LineWidth', 1.1);
yline(10,'--','10 ms hard period');
yline(5,'--','5 ms p99 target');
legend('quadprog solve [ms]','QP build [ms]','Location','best');
xlabel('MPC solve sample'); ylabel('time [ms]');

valid = solveMs(isfinite(solveMs) & solveMs >= 0);
if ~isempty(valid)
    fprintf('Solve timing: mean %.3f ms, p99 %.3f ms, max %.3f ms\n', mean(valid), prctile(valid,99), max(valid));
end
bad = status(:) <= 0;
fprintf('QP bad/failed status fraction: %.2f %%\n', 100*mean(bad));
end

function x = local_data(v)
if isa(v,'timeseries')
    x = v.Data;
elseif isstruct(v) && isfield(v,'signals')
    x = v.signals.values;
elseif isstruct(v) && isfield(v,'Values')
    x = v.Values.Data;
else
    x = v;
end
x = squeeze(x);
end
