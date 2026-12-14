function cmp = compare_matlab_vs_simulink_mpc(simOutOrStruct, cfg)
%COMPARE_MATLAB_VS_SIMULINK_MPC RMS comparison: MATLAB pipeline vs Simulink logs.
%
% Typical use after running traj_tracking_MPC from MATLAB:
%   cfg = pantograph_default_config();
%   slx = slx_init_mpc_workspace(cfg);
%   out = sim('traj_tracking_MPC');
%   cmp = compare_matlab_vs_simulink_mpc(out, cfg);
%
% Also works if the To Workspace variables are in the base workspace:
%   cmp = compare_matlab_vs_simulink_mpc([], cfg);
%
% Expected Simulink variables/logs:
%   EactLog, EdesLog, status, solveTimeMs
% Optional if you add To Workspace blocks:
%   qActLog, qDesLog, uLog

if nargin < 2 || isempty(cfg)
    cfg = pantograph_default_config();
end

% Ensure the MATLAB run uses exactly the same cfg object used for Simulink prep.
res = pantograph_run_simulation(cfg);

slx = struct();
slx.Eact = get_logged_array(simOutOrStruct, 'EactLog', false);
if isempty(slx.Eact)
    slx.Eact = get_cartesian_actual_from_scope_logs(simOutOrStruct);
end
if isempty(slx.Eact)
    error(['Could not find EactLog, and could not reconstruct actual E from ', ...
           'scope logs data_Ex_cm/data_Ey_cm. Run out = sim(''traj_tracking_MPC'') ', ...
           'and check who(out), or enable/repair the EactLog To Workspace block.']);
end
slx.Edes = get_logged_array(simOutOrStruct, 'EdesLog');
slx.status = get_logged_array(simOutOrStruct, 'status', false);
slx.solveMs = get_logged_array(simOutOrStruct, 'solveTimeMs', false);
slx.qAct = get_logged_array(simOutOrStruct, 'qActLog', false);
slx.qDes = get_logged_array(simOutOrStruct, 'qDesLog', false);

[slx.EactData, slx.tEact] = normalize_logged_matrix(slx.Eact, 2, cfg.Ts);
[slx.EdesData, slx.tEdes] = normalize_logged_matrix(slx.Edes, 2, cfg.Ts);

% Simulink Edes/Eact may be logged at different orientations or sample phases.
tCommonEnd = min([res.traj.t(end), slx.tEact(end), slx.tEdes(end)]);
tCommon = (0:cfg.Ts:tCommonEnd).';

EdesMat = interp1(res.traj.t, res.traj.Edes, tCommon, 'previous', 'extrap');
EactMat = interp1(res.traj.t, res.met.Eact, tCommon, 'linear', 'extrap');
EdesSlx = interp1(slx.tEdes, slx.EdesData, tCommon, 'previous', 'extrap');
EactSlx = interp1(slx.tEact, slx.EactData, tCommon, 'linear', 'extrap');

cmp = struct();
cmp.cfg = cfg;
cmp.matlabRes = res;
cmp.t = tCommon;
cmp.EdesMat = EdesMat;
cmp.EactMat = EactMat;
cmp.EdesSlx = EdesSlx;
cmp.EactSlx = EactSlx;

cmp.rms.cartMat_vs_des_m     = rms_rows(EactMat - EdesMat);
cmp.rms.cartSlx_vs_des_m     = rms_rows(EactSlx - EdesSlx);
cmp.rms.cartSlx_vs_mat_m     = rms_rows(EactSlx - EactMat);
cmp.rms.desSlx_vs_desMat_m   = rms_rows(EdesSlx - EdesMat);
cmp.max.cartSlx_vs_mat_m     = max(vecnorm(EactSlx - EactMat,2,2));
cmp.max.desSlx_vs_desMat_m   = max(vecnorm(EdesSlx - EdesMat,2,2));

% Per-axis RMS in mm.
cmp.rms_mm = structfun(@(x) 1000*x, cmp.rms, 'UniformOutput', false);
cmp.max_mm = structfun(@(x) 1000*x, cmp.max, 'UniformOutput', false);

if ~isempty(slx.status)
    [statusData, ~] = normalize_logged_matrix(slx.status, 1, cfg.mpc.TsMPC);
    cmp.qp.badFraction = mean(statusData(:) <= 0);
    cmp.qp.uniqueStatus = unique(statusData(:)).';
else
    cmp.qp.badFraction = NaN;
    cmp.qp.uniqueStatus = [];
end

if ~isempty(slx.solveMs)
    [solveData, ~] = normalize_logged_matrix(slx.solveMs, 1, cfg.mpc.TsMPC);
    valid = solveData(isfinite(solveData) & solveData >= 0);
    if isempty(valid)
        cmp.timing.meanSolveMs = NaN; cmp.timing.p99SolveMs = NaN; cmp.timing.maxSolveMs = NaN;
    else
        cmp.timing.meanSolveMs = mean(valid);
        cmp.timing.p99SolveMs = prctile(valid,99);
        cmp.timing.maxSolveMs = max(valid);
    end
end

print_compare_summary(cmp);
plot_compare(cmp);
end

function x = get_logged_array(simOut, name, required)
if nargin < 3, required = true; end
x = [];

if ~isempty(simOut)
    if isa(simOut,'Simulink.SimulationOutput')
        % Some MATLAB/Simulink releases do not expose/behave consistently
        % with simOut.has(name). Try direct get first; it is the most robust
        % way to read To Workspace variables from SimulationOutput.
        try
            x = simOut.get(name);
        catch
            x = [];
        end
        if isempty(x)
            try
                vars = simOut.who;
                if any(strcmp(vars, name))
                    x = simOut.get(name);
                end
            catch
            end
        end
    elseif isstruct(simOut) && isfield(simOut,name)
        x = simOut.(name);
    end
end

if isempty(x)
    try
        x = evalin('base', name);
    catch
        x = [];
    end
end

if required && isempty(x)
    error('Could not find required Simulink log/To Workspace variable "%s".', name);
end
end

function E = get_cartesian_actual_from_scope_logs(simOut)
% Fallback for the current traj_tracking_MPC.slx:
% The model contains an EactLog To Workspace block inside the Cartesian
% visualization subsystem, but it also has scopes named Ex_cm/Ey_cm whose
% logged variables are data_Ex_cm and data_Ey_cm. These scope logs contain
% two traces each: desired and FK actual, in centimeters. The actual trace is
% column/channel 2. This reconstructs Eact = [Ex_fk, Ey_fk] in meters.
E = [];
ex = get_logged_array(simOut, 'data_Ex_cm', false);
ey = get_logged_array(simOut, 'data_Ey_cm', false);
if isempty(ex) || isempty(ey)
    return;
end
[exData, tx] = normalize_scope_xy(ex);
[eyData, ty] = normalize_scope_xy(ey);
if isempty(exData) || isempty(eyData)
    return;
end
% Scope has [desired, actual] channels according to the model line names:
% Ex_cm: <Ex_d_cm>, Ex_fk_cm ; Ey_cm: <Ey_d_cm>, Ey_fk_cm.
if size(exData,2) < 2 || size(eyData,2) < 2
    return;
end
N = min(size(exData,1), size(eyData,1));
Edata = [exData(1:N,2), eyData(1:N,2)] / 100; % cm -> m
if ~isempty(tx) && numel(tx) >= N
    E = timeseries(Edata, tx(1:N));
elseif ~isempty(ty) && numel(ty) >= N
    E = timeseries(Edata, ty(1:N));
else
    E = Edata;
end
end

function [data,t] = normalize_scope_xy(x)
% Normalize Scope logging formats. Handles numeric arrays, structures, and
% Dataset/timeseries-like objects where possible.
t = [];
data = [];
if isa(x,'timeseries')
    data = squeeze(x.Data); t = x.Time(:); return;
end
if isa(x,'Simulink.SimulationData.Dataset')
    try
        el = x{1};
        vals = el.Values;
        data = squeeze(vals.Data); t = vals.Time(:); return;
    catch
    end
end
if isstruct(x)
    if isfield(x,'time'), t = x.time(:); end
    if isfield(x,'signals')
        try
            data = squeeze(x.signals.values); return;
        catch
        end
    end
end
try
    data = squeeze(x);
catch
    data = [];
end
if ~isempty(data) && size(data,1) < size(data,2) && size(data,1) <= 4
    data = data.';
end
end

function [data, t] = normalize_logged_matrix(x, nColsExpected, TsFallback)
% Returns N x nColsExpected data and N x 1 time vector.
if isa(x,'timeseries')
    data = squeeze(x.Data);
    t = x.Time(:);
elseif isstruct(x) && isfield(x,'time') && isfield(x,'signals')
    data = squeeze(x.signals.values);
    t = x.time(:);
elseif isstruct(x) && isfield(x,'Values')
    data = squeeze(x.Values.Data);
    t = x.Values.Time(:);
else
    data = squeeze(x);
    t = [];
end

if isempty(data)
    t = [];
    return;
end

% Common To Workspace shapes: N x 2, 2 x N, 1 x 2 x N, N x 1 x 2.
if isvector(data)
    data = data(:);
else
    sz = size(data);
    if numel(sz) == 2
        if size(data,2) ~= nColsExpected && size(data,1) == nColsExpected
            data = data.';
        end
    else
        data = reshape(data, [], nColsExpected);
    end
end

if size(data,2) ~= nColsExpected && nColsExpected == 1
    data = data(:);
end

if isempty(t) || numel(t) ~= size(data,1)
    t = (0:size(data,1)-1).' * TsFallback;
end
end

function r = rms_rows(X)
valid = all(isfinite(X),2);
if ~any(valid), r = NaN; return; end
r = sqrt(mean(sum(X(valid,:).^2,2)));
end

function print_compare_summary(cmp)
fprintf('\n=== MATLAB vs Simulink MPC RMS comparison ===\n');
fprintf('Config: path=%s, T_total=%.3f s, deriv=%s, moveBlocking=%d, estimator=%s\n', ...
    cmp.cfg.path.type, cmp.cfg.T_total, cmp.cfg.deriv.method, cmp.cfg.mpc.useMoveBlocking, cmp.cfg.estimator.type);
fprintf('MATLAB actual vs MATLAB desired : %.4f mm RMS\n', 1000*cmp.rms.cartMat_vs_des_m);
fprintf('Simulink actual vs Simulink desired: %.4f mm RMS\n', 1000*cmp.rms.cartSlx_vs_des_m);
fprintf('Simulink actual vs MATLAB actual : %.4f mm RMS, max %.4f mm\n', ...
    1000*cmp.rms.cartSlx_vs_mat_m, 1000*cmp.max.cartSlx_vs_mat_m);
fprintf('Simulink desired vs MATLAB desired: %.6f mm RMS, max %.6f mm\n', ...
    1000*cmp.rms.desSlx_vs_desMat_m, 1000*cmp.max.desSlx_vs_desMat_m);
if isfield(cmp,'qp') && ~isnan(cmp.qp.badFraction)
    fprintf('QP bad/failed status fraction: %.3f %%\n', 100*cmp.qp.badFraction);
    fprintf('QP statuses seen: %s\n', mat2str(cmp.qp.uniqueStatus));
end
if isfield(cmp,'timing')
    fprintf('Solve time: mean %.3f ms, p99 %.3f ms, max %.3f ms\n', ...
        cmp.timing.meanSolveMs, cmp.timing.p99SolveMs, cmp.timing.maxSolveMs);
end
fprintf('============================================\n\n');
end

function plot_compare(cmp)
figure('Name','MATLAB vs Simulink Cartesian overlay'); hold on; grid on; axis equal;
plot(cmp.EdesMat(:,1), cmp.EdesMat(:,2), 'LineWidth', 1.2);
plot(cmp.EactMat(:,1), cmp.EactMat(:,2), 'LineWidth', 1.2);
plot(cmp.EactSlx(:,1), cmp.EactSlx(:,2), '--', 'LineWidth', 1.2);
legend('desired','MATLAB actual','Simulink actual','Location','best');
xlabel('E_x [m]'); ylabel('E_y [m]');

figure('Name','MATLAB vs Simulink Cartesian error norm'); hold on; grid on;
plot(cmp.t, 1000*vecnorm(cmp.EactMat-cmp.EdesMat,2,2), 'LineWidth', 1.1);
plot(cmp.t, 1000*vecnorm(cmp.EactSlx-cmp.EdesSlx,2,2), 'LineWidth', 1.1);
plot(cmp.t, 1000*vecnorm(cmp.EactSlx-cmp.EactMat,2,2), '--', 'LineWidth', 1.1);
legend('MATLAB |E-E_d|','Simulink |E-E_d|','|E_{slx}-E_{mat}|','Location','best');
xlabel('time [s]'); ylabel('error [mm]');
end
