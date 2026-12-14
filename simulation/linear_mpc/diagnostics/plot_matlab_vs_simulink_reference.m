function refcmp = plot_matlab_vs_simulink_reference(simOutOrStruct, cfg, slx)
%PLOT_MATLAB_VS_SIMULINK_REFERENCE Compare MATLAB trajectory reference and Simulink ENow log.
%
% The current traj_tracking_MPC.slx logs EdesLog from REFERENCE PREVIEW output 7,
% i.e. ENow, not the full EPreview matrix entering the MPC. ENow should be the
% fast 2 ms display/diagnostic reference if the REFERENCE PREVIEW block runs at
% cfg.Ts. The preview matrices are consumed by the MPC at 10 ms through the MPC
% subsystem sample time; they should not be used as the 2 ms tracking reference.
%
% Typical use:
%   TRAJ_TRACKING_MPC_CONFIG
%   out = sim('traj_tracking_MPC');
%   refcmp = plot_matlab_vs_simulink_reference(out, cfg, slx);
%
% If simOutOrStruct is empty, this function tries to read EdesLog from the base
% workspace.

if nargin < 2 || isempty(cfg)
    cfg = pantograph_default_config();
end
if nargin < 3 || isempty(slx)
    if evalin('base','exist(''slx'',''var'')')
        slx = evalin('base','slx');
    else
        slx = slx_init_mpc_workspace(cfg);
    end
end

traj = pantograph_generate_trajectory(cfg);

EdesLogRaw = get_logged_array_refcmp(simOutOrStruct, 'EdesLog', true);
[EslxLog, tslxLog] = normalize_logged_matrix_refcmp(EdesLogRaw, 2, cfg.Ts);

% Native MATLAB references: direct trajectory generation and the exact table sent
% to Simulink by slx_init_mpc_workspace/slx_prepare_reference_tables.
tMat = traj.t(:);
EMat = traj.Edes;
tTable = slx.ref.t(:);
ETable = slx.ref.E;

% Compare on the actual Simulink ENow timestamps first. This avoids accidentally
% inventing agreement/disagreement by resampling everything to an assumed grid.
Tend = min([tMat(end), tTable(end), tslxLog(end)]);
validSlx = tslxLog <= Tend + 10*eps;
tCmpNative = tslxLog(validSlx);
EslxNative = EslxLog(validSlx,:);
EMatAtSlx = interp1(tMat, EMat, tCmpNative, 'previous', 'extrap');
ETableAtSlx = interp1(tTable, ETable, tCmpNative, 'previous', 'extrap');

% Also compare on the intended fast grid. This is the plot you want when asking:
% "does ENow match the 2 ms reference I want to compare against Eactual?"
tFast = (0:cfg.Ts:Tend).';
EMatFast = interp1(tMat, EMat, tFast, 'previous', 'extrap');
ETableFast = interp1(tTable, ETable, tFast, 'previous', 'extrap');
EslxFast = interp1(tslxLog, EslxLog, tFast, 'previous', 'extrap');

refcmp = struct();
refcmp.tSlxLog = tslxLog;
refcmp.EslxLog = EslxLog;
refcmp.tFast = tFast;
refcmp.EMatFast = EMatFast;
refcmp.ETableFast = ETableFast;
refcmp.EslxFast = EslxFast;
refcmp.rms.SlxENow_vs_MatlabTraj_native_m = rms_rows_refcmp(EslxNative - EMatAtSlx);
refcmp.rms.SlxENow_vs_SlxTable_native_m   = rms_rows_refcmp(EslxNative - ETableAtSlx);
refcmp.rms.SlxENow_vs_MatlabTraj_fast_m   = rms_rows_refcmp(EslxFast - EMatFast);
refcmp.rms.SlxTable_vs_MatlabTraj_fast_m  = rms_rows_refcmp(ETableFast - EMatFast);
refcmp.max.SlxENow_vs_MatlabTraj_fast_m   = max(vecnorm(EslxFast - EMatFast,2,2));
refcmp.max.SlxTable_vs_MatlabTraj_fast_m  = max(vecnorm(ETableFast - EMatFast,2,2));

if numel(tslxLog) >= 3
    dt = diff(tslxLog(:));
    refcmp.sampleTime.median = median(dt(isfinite(dt) & dt > 0));
    refcmp.sampleTime.uniqueRounded = unique(round(dt(isfinite(dt) & dt > 0), 9)).';
else
    refcmp.sampleTime.median = NaN;
    refcmp.sampleTime.uniqueRounded = [];
end

print_refcmp_summary(refcmp, cfg);
plot_refcmp_figures(refcmp, cfg);
end

function print_refcmp_summary(refcmp, cfg)
fprintf('\n=== MATLAB vs Simulink reference comparison ===\n');
fprintf('Config: path=%s, T_total=%.3f s, deriv=%s, Ts=%.4f s\n', ...
    cfg.path.type, cfg.T_total, cfg.deriv.method, cfg.Ts);
fprintf('Logged Simulink EdesLog samples: %d\n', numel(refcmp.tSlxLog));
fprintf('Median logged EdesLog sample time: %.6f s\n', refcmp.sampleTime.median);
fprintf('Simulink ENow vs MATLAB traj, native timestamps: %.6f mm RMS\n', ...
    1000*refcmp.rms.SlxENow_vs_MatlabTraj_native_m);
fprintf('Simulink ENow vs slx.ref table, native timestamps: %.6f mm RMS\n', ...
    1000*refcmp.rms.SlxENow_vs_SlxTable_native_m);
fprintf('Simulink ENow vs MATLAB traj, %.1f ms grid: %.6f mm RMS, max %.6f mm\n', ...
    1000*cfg.Ts, 1000*refcmp.rms.SlxENow_vs_MatlabTraj_fast_m, ...
    1000*refcmp.max.SlxENow_vs_MatlabTraj_fast_m);
fprintf('slx.ref table vs MATLAB traj, %.1f ms grid: %.6f mm RMS, max %.6f mm\n', ...
    1000*cfg.Ts, 1000*refcmp.rms.SlxTable_vs_MatlabTraj_fast_m, ...
    1000*refcmp.max.SlxTable_vs_MatlabTraj_fast_m);
fprintf('==============================================\n\n');
end

function plot_refcmp_figures(refcmp, cfg)
figure('Name','Reference path overlay: MATLAB trajectory vs Simulink ENow'); hold on; grid on; axis equal;
plot(refcmp.EMatFast(:,1), refcmp.EMatFast(:,2), 'LineWidth', 1.4);
plot(refcmp.ETableFast(:,1), refcmp.ETableFast(:,2), '--', 'LineWidth', 1.1);
plot(refcmp.EslxFast(:,1), refcmp.EslxFast(:,2), ':', 'LineWidth', 1.6);
legend('MATLAB traj.Edes','slx.ref.E table','Simulink EdesLog / ENow','Location','best');
xlabel('E_x [m]'); ylabel('E_y [m]');
title(sprintf('Reference path overlay, %s, Ts=%.1f ms', cfg.path.type, 1000*cfg.Ts));

figure('Name','Reference time traces: MATLAB vs Simulink ENow'); hold on; grid on;
plot(refcmp.tFast, 1000*refcmp.EMatFast(:,1), 'LineWidth', 1.2);
plot(refcmp.tFast, 1000*refcmp.EslxFast(:,1), '--', 'LineWidth', 1.0);
plot(refcmp.tFast, 1000*refcmp.EMatFast(:,2), 'LineWidth', 1.2);
plot(refcmp.tFast, 1000*refcmp.EslxFast(:,2), '--', 'LineWidth', 1.0);
legend('MATLAB E_x','SLX E_x','MATLAB E_y','SLX E_y','Location','best');
xlabel('time [s]'); ylabel('reference [mm]');

figure('Name','Reference difference norm: Simulink ENow minus MATLAB'); hold on; grid on;
plot(refcmp.tFast, 1000*vecnorm(refcmp.EslxFast - refcmp.EMatFast,2,2), 'LineWidth', 1.2);
xlabel('time [s]'); ylabel('|E_{SLX,now} - E_{MATLAB}| [mm]');
title('Fast-grid reference mismatch');
end

function x = get_logged_array_refcmp(simOut, name, required)
if nargin < 3, required = true; end
x = [];
if ~isempty(simOut)
    if isa(simOut,'Simulink.SimulationOutput')
        try, x = simOut.get(name); catch, x = []; end
    elseif isstruct(simOut) && isfield(simOut,name)
        x = simOut.(name);
    end
end
if isempty(x)
    try, x = evalin('base', name); catch, x = []; end
end
if required && isempty(x)
    error('Could not find required Simulink log/To Workspace variable "%s".', name);
end
end

function [data, t] = normalize_logged_matrix_refcmp(x, nColsExpected, TsFallback)
if isa(x,'timeseries')
    data = squeeze(x.Data); t = x.Time(:);
elseif isstruct(x) && isfield(x,'time') && isfield(x,'signals')
    data = squeeze(x.signals.values); t = x.time(:);
elseif isa(x,'Simulink.SimulationData.Dataset')
    vals = x{1}.Values; data = squeeze(vals.Data); t = vals.Time(:);
else
    data = squeeze(x); t = [];
end
if isempty(data), error('Logged reference is empty.'); end
if isvector(data)
    data = data(:);
else
    if size(data,2) ~= nColsExpected && size(data,1) == nColsExpected
        data = data.';
    elseif ndims(data) > 2
        data = reshape(data, [], nColsExpected);
    end
end
if size(data,2) ~= nColsExpected
    error('Expected logged %d-column reference, got size %s.', nColsExpected, mat2str(size(data)));
end
if isempty(t) || numel(t) ~= size(data,1)
    t = (0:size(data,1)-1).' * TsFallback;
end
end

function r = rms_rows_refcmp(X)
valid = all(isfinite(X),2);
if ~any(valid), r = NaN; else, r = sqrt(mean(sum(X(valid,:).^2,2))); end
end
