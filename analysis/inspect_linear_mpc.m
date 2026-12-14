% Recorded Tux trial. Diagnostic thresholds below are historical settings.
% Hardware MPC log inspection:
% - Cartesian / joint tracking
% - voltage saturation
% - input-rate dV diagnostics
% - omega_hat sanity check against differentiated encoder position
% - spectra for oscillation debugging
%
% Expected data rows:
%  1  time [s]
%  2  VmA [V]
%  3  thetaA_desired [deg]
%  4  thetaA_measured [deg]
%  5  omega_hatA [rad/s]  (if your log is deg/s, set omegaHatIsDegPerSec=true below)
%  6  VmB [V]
%  7  thetaB_desired [deg]
%  8  thetaB_measured [deg]
%  9  omega_hatB [rad/s]
% 10  Ex_desired [cm]
% 11  Ey_desired [cm]
% 12  Ex_fk [cm]
% 13  Ey_fk [cm]

data_name = fullfile(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'tracking'), ...
    'MPClogs_05-Jun-2026_12-45-06.mat');
% Hardware/controller settings for diagnostics only.
VlimAbs = 2.0;          % final voltage saturation, V. Change to 1.5 if using +/-1.5 V.
dVlim   = 0.7;         % dV limit in V per MPC update.
Ts_mpc  = 0.010;        % MPC update period [s].
omegaHatIsDegPerSec = false;  % true if omega_hat rows are logged in deg/s instead of rad/s.

% Time window for optional post-transient statistics. Set [] to use full log.
statsTimeWindow = [];   % example: [2.5 inf]

S = load(data_name, 'data');
data = S.data;
assert(size(data,1)==13, 'Expected a 13-row recording.');
%% PARSE COLUMNS
t = data(1,:).';

VmA = data(2,:).';
qA_des_deg = data(3,:).';
qA_deg     = data(4,:).';
wA_hat     = data(5,:).';

VmB = data(6,:).';
qB_des_deg = data(7,:).';
qB_deg     = data(8,:).';
wB_hat     = data(9,:).';

Ex_des_cm = data(10,:).';
Ey_des_cm = data(11,:).';
Ex_fk_cm  = data(12,:).';
Ey_fk_cm  = data(13,:).';

if omegaHatIsDegPerSec
    wA_hat = deg2rad(wA_hat);
    wB_hat = deg2rad(wB_hat);
end

%% CLEAN DATA
valid = isfinite(t) & isfinite(VmA) & isfinite(VmB) & ...
        isfinite(qA_des_deg) & isfinite(qA_deg) & isfinite(wA_hat) & ...
        isfinite(qB_des_deg) & isfinite(qB_deg) & isfinite(wB_hat) & ...
        isfinite(Ex_des_cm) & isfinite(Ey_des_cm) & ...
        isfinite(Ex_fk_cm) & isfinite(Ey_fk_cm);

t = t(valid);
VmA = VmA(valid); VmB = VmB(valid);
qA_des_deg = qA_des_deg(valid); qA_deg = qA_deg(valid); wA_hat = wA_hat(valid);
qB_des_deg = qB_des_deg(valid); qB_deg = qB_deg(valid); wB_hat = wB_hat(valid);
Ex_des_cm = Ex_des_cm(valid); Ey_des_cm = Ey_des_cm(valid);
Ex_fk_cm  = Ex_fk_cm(valid);  Ey_fk_cm  = Ey_fk_cm(valid);

% Sort by time if needed.
[t,ord] = sort(t);
VmA = VmA(ord); VmB = VmB(ord);
qA_des_deg = qA_des_deg(ord); qA_deg = qA_deg(ord); wA_hat = wA_hat(ord);
qB_des_deg = qB_des_deg(ord); qB_deg = qB_deg(ord); wB_hat = wB_hat(ord);
Ex_des_cm = Ex_des_cm(ord); Ey_des_cm = Ey_des_cm(ord);
Ex_fk_cm  = Ex_fk_cm(ord);  Ey_fk_cm  = Ey_fk_cm(ord);

% Remove duplicate timestamps if present.
[tu,ia] = unique(t,'stable');
if numel(tu) < numel(t)
    fprintf('Removed %d duplicate timestamp samples.\n', numel(t)-numel(tu));
    t = t(ia);
    VmA = VmA(ia); VmB = VmB(ia);
    qA_des_deg = qA_des_deg(ia); qA_deg = qA_deg(ia); wA_hat = wA_hat(ia);
    qB_des_deg = qB_des_deg(ia); qB_deg = qB_deg(ia); wB_hat = wB_hat(ia);
    Ex_des_cm = Ex_des_cm(ia); Ey_des_cm = Ey_des_cm(ia);
    Ex_fk_cm  = Ex_fk_cm(ia);  Ey_fk_cm  = Ey_fk_cm(ia);
end

Ts_fast = median(diff(t));
Fs = 1/Ts_fast;
M = round(Ts_mpc/Ts_fast);

%% ERRORS
% Cartesian error
%e = actual - desired
eX_cm = Ex_fk_cm - Ex_des_cm;
eY_cm = Ey_fk_cm - Ey_des_cm;
eNorm_cm = hypot(eX_cm, eY_cm);

eX_mm = 10*eX_cm;
eY_mm = 10*eY_cm;
eNorm_mm = 10*eNorm_cm;

% Joint errors
eA_deg = qA_deg - qA_des_deg;
eB_deg = qB_deg - qB_des_deg;

% Windowed stats mask
if isempty(statsTimeWindow)
    statMask = true(size(t));
    statsLabel = 'full log';
else
    statMask = t >= statsTimeWindow(1) & t <= statsTimeWindow(2);
    statsLabel = sprintf('%.3f <= t <= %.3f s', statsTimeWindow(1), statsTimeWindow(2));
end

%% SUMMARY PRINTS
fprintf('\n=== MPC hardware log summary ===\n');
fprintf('File: %s\n', data_name);
fprintf('Samples: %d\n', numel(t));
fprintf('Duration: %.3f s\n', t(end)-t(1));
fprintf('Median Ts_fast: %.6f s\n', Ts_fast);
fprintf('MPC Ts: %.6f s, M = %d fast samples/update\n', Ts_mpc, M);
fprintf('Stats window: %s\n', statsLabel);

fprintf('\nCartesian error:\n');
fprintf('  RMS |Eerr|  = %.3f mm\n', local_rms(eNorm_mm(statMask)));
fprintf('  Max |Eerr|  = %.3f mm\n', max(eNorm_mm(statMask)));
fprintf('  95%% |Eerr|   = %.3f mm\n', prctile(eNorm_mm(statMask),95));
fprintf('  RMS Ex err = %.3f mm\n', local_rms(eX_mm(statMask)));
fprintf('  RMS Ey err = %.3f mm\n', local_rms(eY_mm(statMask)));

fprintf('\nJoint error:\n');
fprintf('  RMS qA err = %.3f deg\n', local_rms(eA_deg(statMask)));
fprintf('  Max qA err = %.3f deg\n', max(abs(eA_deg(statMask))));
fprintf('  RMS qB err = %.3f deg\n', local_rms(eB_deg(statMask)));
fprintf('  Max qB err = %.3f deg\n', max(abs(eB_deg(statMask))));

fprintf('\nVoltage:\n');
fprintf('  VmA min/max = %.3f / %.3f V\n', min(VmA(statMask)), max(VmA(statMask)));
fprintf('  VmB min/max = %.3f / %.3f V\n', min(VmB(statMask)), max(VmB(statMask)));
fprintf('  VmA RMS = %.3f V\n', local_rms(VmA(statMask)));
fprintf('  VmB RMS = %.3f V\n', local_rms(VmB(statMask)));
fprintf('  VmA saturation fraction at ±%.2f V: %.2f %%\n', VlimAbs, ...
    100*mean(abs(VmA(statMask)) >= 0.99*VlimAbs));
fprintf('  VmB saturation fraction at ±%.2f V: %.2f %%\n', VlimAbs, ...
    100*mean(abs(VmB(statMask)) >= 0.99*VlimAbs));
fprintf('===============================\n\n');

%% 1) Cartesian path comparison
figure('Name','Cartesian path tracking');
plot(Ex_des_cm, Ey_des_cm, 'LineWidth', 1.5); hold on
plot(Ex_fk_cm, Ey_fk_cm, 'LineWidth', 1.2);
axis equal; grid on
xlabel('E_x [cm]');
ylabel('E_y [cm]');
legend('Desired E', 'Actual FK(q)', 'Location','best');
title('Cartesian path: desired vs actual');

%% 2) Cartesian path with time coloring
figure('Name','Actual path time-colored');
scatter(Ex_fk_cm, Ey_fk_cm, 12, t, 'filled'); hold on
plot(Ex_des_cm, Ey_des_cm, 'k--', 'LineWidth', 1.0);
axis equal; grid on
xlabel('E_x [cm]');
ylabel('E_y [cm]');
cb = colorbar;
ylabel(cb,'time [s]');
title('Actual FK path colored by time');

%% 3) Cartesian error versus time
figure('Name','Cartesian tracking error');
plot(t, eX_mm, 'LineWidth', 1.0); hold on
plot(t, eY_mm, 'LineWidth', 1.0);
plot(t, eNorm_mm, 'LineWidth', 1.3);
grid on
xlabel('time [s]');
ylabel('error [mm]');
legend('E_x actual - desired', 'E_y actual - desired', '|E error|', ...
    'Location','best');
title('Cartesian tracking error');

%% 4) Joint tracking
figure('Name','Joint tracking');
subplot(2,1,1)
plot(t, qA_des_deg, '--', 'LineWidth', 1.2); hold on
plot(t, qA_deg, 'LineWidth', 1.0);
grid on
ylabel('\theta_A [deg]');
legend('desired','actual','Location','best');
title('Joint A tracking');

subplot(2,1,2)
plot(t, qB_des_deg, '--', 'LineWidth', 1.2); hold on
plot(t, qB_deg, 'LineWidth', 1.0);
grid on
xlabel('time [s]');
ylabel('\theta_B [deg]');
legend('desired','actual','Location','best');
title('Joint B tracking');

%% 5) Joint errors
figure('Name','Joint tracking errors');
plot(t, eA_deg, 'LineWidth', 1.0); hold on
plot(t, eB_deg, 'LineWidth', 1.0);
grid on
xlabel('time [s]');
ylabel('joint error [deg]');
legend('q_A actual - desired','q_B actual - desired','Location','best');
title('Joint tracking errors');

%% 6) Voltages and saturation
figure('Name','MPC voltages');
plot(t, VmA, 'LineWidth', 1.0); hold on
plot(t, VmB, 'LineWidth', 1.0);
yline(VlimAbs,'k--');
yline(-VlimAbs,'k--');
grid on
xlabel('time [s]');
ylabel('voltage [V]');
legend('V_A','V_B',sprintf('+%.2f V',VlimAbs),sprintf('-%.2f V',VlimAbs),'Location','best');
title('MPC command voltages after saturation');

%% 7) Error overlay on path: quiver plot
skip = max(1, round(numel(t)/250));

figure('Name','Cartesian error vectors on path');
plot(Ex_des_cm, Ey_des_cm, 'LineWidth', 1.3); hold on
plot(Ex_fk_cm, Ey_fk_cm, 'LineWidth', 1.0);
quiver(Ex_des_cm(1:skip:end), Ey_des_cm(1:skip:end), ...
       eX_cm(1:skip:end), eY_cm(1:skip:end), ...
       0, 'LineWidth', 0.8);
axis equal; grid on
xlabel('E_x [cm]');
ylabel('E_y [cm]');
legend('Desired','Actual','Actual - desired vectors','Location','best');
title('Where the path deviates');

%% 8) Oscillation quick check using Cartesian error spectrum
errSig = eNorm_mm - mean(eNorm_mm);
[f, P1] = one_sided_amp_spectrum(errSig, Fs);

fmin = 0.5;
idx = f > fmin;
[~,imax] = max(P1(idx));
fidx = find(idx);
dominantFreq = f(fidx(imax));

fprintf('Dominant |E error| oscillation frequency above %.1f Hz: %.3f Hz\n', ...
    fmin, dominantFreq);

figure('Name','Cartesian error spectrum');
plot(f, P1, 'LineWidth', 1.0);
xlim([0 30]);
grid on
xlabel('frequency [Hz]');
ylabel('|FFT(|E error|)| [mm]');
title(sprintf('Error spectrum, dominant above %.1f Hz: %.2f Hz', ...
    fmin, dominantFreq));

%% 9) Input rate / dV diagnostics
% Fast-sample voltage differences. If voltage is ZOH-held from the MPC
% output, visible nonzero fast jumps are the per-MPC-update jumps.
dVmA_fast = [0; diff(VmA)];
dVmB_fast = [0; diff(VmB)];

jumpTol = max(1e-8, 1e-5*max([1; abs(VmA); abs(VmB)]));
jumpA = abs(dVmA_fast) > jumpTol;
jumpB = abs(dVmB_fast) > jumpTol;

% Phase-based extraction every M samples. This assumes t(1) is aligned with MPC update.
idx_mpc = 1:M:numel(t);
t_mpc = t(idx_mpc);
VmA_mpc = VmA(idx_mpc);
VmB_mpc = VmB(idx_mpc);
dVmA_mpc = [0; diff(VmA_mpc)];
dVmB_mpc = [0; diff(VmB_mpc)];

fprintf('\nInput-rate diagnostic:\n');
fprintf('  Ts_fast = %.6f s\n', Ts_fast);
fprintf('  Ts_mpc  = %.6f s\n', Ts_mpc);
fprintf('  M = Ts_mpc/Ts_fast = %d fast samples per MPC update\n', M);
fprintf('  dVlim = %.5f V / MPC update\n', dVlim);

fprintf('  max |dVmA_fast| = %.5f V / fast sample\n', max(abs(dVmA_fast(statMask))));
fprintf('  max |dVmB_fast| = %.5f V / fast sample\n', max(abs(dVmB_fast(statMask))));

if any(jumpA & statMask)
    fprintf('  max visible nonzero jump A = %.5f V\n', max(abs(dVmA_fast(jumpA & statMask))));
else
    fprintf('  no visible nonzero jumps detected for A above tolerance %.2e\n', jumpTol);
end

if any(jumpB & statMask)
    fprintf('  max visible nonzero jump B = %.5f V\n', max(abs(dVmB_fast(jumpB & statMask))));
else
    fprintf('  no visible nonzero jumps detected for B above tolerance %.2e\n', jumpTol);
end

fprintf('  phase-sampled max |dVmA_mpc| = %.5f V / MPC update\n', max(abs(dVmA_mpc)));
fprintf('  phase-sampled max |dVmB_mpc| = %.5f V / MPC update\n', max(abs(dVmB_mpc)));

fprintf('  fast-jump dVA usage = %.1f %%\n', 100*max(abs(dVmA_fast(statMask)))/dVlim);
fprintf('  fast-jump dVB usage = %.1f %%\n', 100*max(abs(dVmB_fast(statMask)))/dVlim);
fprintf('  phase-MPC dVA usage = %.1f %%\n', 100*max(abs(dVmA_mpc))/dVlim);
fprintf('  phase-MPC dVB usage = %.1f %%\n', 100*max(abs(dVmB_mpc))/dVlim);

fprintf('  fraction |dVA_fast| > 90%% dVlim = %.2f %%\n', ...
    100*mean(abs(dVmA_fast(statMask)) > 0.9*dVlim));
fprintf('  fraction |dVB_fast| > 90%% dVlim = %.2f %%\n', ...
    100*mean(abs(dVmB_fast(statMask)) > 0.9*dVlim));

figure('Name','Voltage input-rate dV');
subplot(2,1,1)
plot(t, dVmA_fast, 'LineWidth', 1.0); hold on
yline(dVlim,'k--');
yline(-dVlim,'k--');
grid on
ylabel('\Delta V_A [V / fast sample]');
title('Fast-sample voltage difference');
legend('\Delta V_A','+dV limit','-dV limit','Location','best');

subplot(2,1,2)
plot(t, dVmB_fast, 'LineWidth', 1.0); hold on
yline(dVlim,'k--');
yline(-dVlim,'k--');
grid on
xlabel('time [s]');
ylabel('\Delta V_B [V / fast sample]');
legend('\Delta V_B','+dV limit','-dV limit','Location','best');

figure('Name','MPC-update sampled voltage input-rate');
subplot(2,1,1)
stairs(t_mpc, dVmA_mpc, 'LineWidth', 1.0); hold on
yline(dVlim,'k--');
yline(-dVlim,'k--');
grid on
ylabel('\Delta V_A [V / MPC update]');
title('Voltage difference sampled every MPC update');
legend('\Delta V_A','+dV limit','-dV limit','Location','best');

subplot(2,1,2)
stairs(t_mpc, dVmB_mpc, 'LineWidth', 1.0); hold on
yline(dVlim,'k--');
yline(-dVlim,'k--');
grid on
xlabel('time [s]');
ylabel('\Delta V_B [V / MPC update]');
legend('\Delta V_B','+dV limit','-dV limit','Location','best');

%% 10) omega_hat sanity check versus differentiated measured position
qA_rad = deg2rad(qA_deg);
qB_rad = deg2rad(qB_deg);

% Raw numerical derivative: useful but noisy.
wA_grad_raw = gradient(qA_rad, t);
wB_grad_raw = gradient(qB_rad, t);

% Smooth derivative estimate. Uses sgolayfilt if available, otherwise movmean.
sgolayOrder = 3;
sgolayWindow = round(0.101/Ts_fast);   % about 100 ms
if mod(sgolayWindow,2) == 0
    sgolayWindow = sgolayWindow + 1;
end
sgolayWindow = max(sgolayWindow, sgolayOrder + 2 + mod(sgolayOrder + 2 + 1,2));
sgolayWindow = min(sgolayWindow, numel(t) - 1 + mod(numel(t),2));
if mod(sgolayWindow,2) == 0
    sgolayWindow = sgolayWindow - 1;
end

try
    qA_smooth = sgolayfilt(qA_rad, sgolayOrder, sgolayWindow);
    qB_smooth = sgolayfilt(qB_rad, sgolayOrder, sgolayWindow);
    usedSgolay = true;
catch
    win = max(3, round(0.101/Ts_fast));
    qA_smooth = movmean(qA_rad, win);
    qB_smooth = movmean(qB_rad, win);
    usedSgolay = false;
end

wA_meas_smooth = gradient(qA_smooth, t);
wB_meas_smooth = gradient(qB_smooth, t);

wA_err = wA_hat - wA_meas_smooth;
wB_err = wB_hat - wB_meas_smooth;

fprintf('\nomega_hat diagnostic:\n');
if usedSgolay
    fprintf('  measurement derivative: Savitzky-Golay order %d, window %d samples = %.3f s\n', ...
        sgolayOrder, sgolayWindow, sgolayWindow*Ts_fast);
else
    fprintf('  measurement derivative: movmean fallback, window %d samples = %.3f s\n', ...
        win, win*Ts_fast);
end

fprintf('  omega_hat A min/max = %.3f / %.3f rad/s\n', min(wA_hat(statMask)), max(wA_hat(statMask)));
fprintf('  omega_hat B min/max = %.3f / %.3f rad/s\n', min(wB_hat(statMask)), max(wB_hat(statMask)));
fprintf('  smooth meas omega A min/max = %.3f / %.3f rad/s\n', min(wA_meas_smooth(statMask)), max(wA_meas_smooth(statMask)));
fprintf('  smooth meas omega B min/max = %.3f / %.3f rad/s\n', min(wB_meas_smooth(statMask)), max(wB_meas_smooth(statMask)));
fprintf('  RMS omega_hat - smooth_derivative A = %.3f rad/s\n', local_rms(wA_err(statMask)));
fprintf('  RMS omega_hat - smooth_derivative B = %.3f rad/s\n', local_rms(wB_err(statMask)));

figure('Name','Observer velocity check');
subplot(2,1,1)
plot(t, wA_hat, 'LineWidth', 1.0); hold on
plot(t, wA_grad_raw, ':', 'LineWidth', 0.8);
plot(t, wA_meas_smooth, '--', 'LineWidth', 1.0);
grid on
ylabel('\omega_A [rad/s]');
legend('\omega_{hat,A}','gradient(q_A) raw','smoothed derivative','Location','best');
title('Motor A velocity estimate sanity check');

subplot(2,1,2)
plot(t, wB_hat, 'LineWidth', 1.0); hold on
plot(t, wB_grad_raw, ':', 'LineWidth', 0.8);
plot(t, wB_meas_smooth, '--', 'LineWidth', 1.0);
grid on
xlabel('time [s]');
ylabel('\omega_B [rad/s]');
legend('\omega_{hat,B}','gradient(q_B) raw','smoothed derivative','Location','best');
title('Motor B velocity estimate sanity check');

figure('Name','Observer velocity mismatch');
subplot(2,1,1)
plot(t, wA_err, 'LineWidth', 1.0);
grid on
ylabel('\omega_{hat,A} - \omega_{meas,A} [rad/s]');
title('Velocity-estimate mismatch A');

subplot(2,1,2)
plot(t, wB_err, 'LineWidth', 1.0);
grid on
xlabel('time [s]');
ylabel('\omega_{hat,B} - \omega_{meas,B} [rad/s]');
title('Velocity-estimate mismatch B');

%% 11) Spectral diagnostics: voltage, dV, joint error, omega mismatch
[fSpec, PA_e]  = one_sided_amp_spectrum(eA_deg - mean(eA_deg), Fs);
[~,     PB_e]  = one_sided_amp_spectrum(eB_deg - mean(eB_deg), Fs);
[~,     PA_v]  = one_sided_amp_spectrum(VmA - mean(VmA), Fs);
[~,     PB_v]  = one_sided_amp_spectrum(VmB - mean(VmB), Fs);
[~,     PA_dv] = one_sided_amp_spectrum(dVmA_fast - mean(dVmA_fast), Fs);
[~,     PB_dv] = one_sided_amp_spectrum(dVmB_fast - mean(dVmB_fast), Fs);
[~,     PA_we] = one_sided_amp_spectrum(wA_err - mean(wA_err), Fs);
[~,     PB_we] = one_sided_amp_spectrum(wB_err - mean(wB_err), Fs);

% Dominant frequencies above fmin.
dom_eA  = dominant_frequency(fSpec, PA_e, fmin);
dom_eB  = dominant_frequency(fSpec, PB_e, fmin);
dom_vA  = dominant_frequency(fSpec, PA_v, fmin);
dom_vB  = dominant_frequency(fSpec, PB_v, fmin);
dom_dvA = dominant_frequency(fSpec, PA_dv, fmin);
dom_dvB = dominant_frequency(fSpec, PB_dv, fmin);
dom_wA  = dominant_frequency(fSpec, PA_we, fmin);
dom_wB  = dominant_frequency(fSpec, PB_we, fmin);

fprintf('\nDominant frequencies above %.1f Hz:\n', fmin);
fprintf('  q error:     A %.2f Hz, B %.2f Hz\n', dom_eA, dom_eB);
fprintf('  voltage:     A %.2f Hz, B %.2f Hz\n', dom_vA, dom_vB);
fprintf('  dV:          A %.2f Hz, B %.2f Hz\n', dom_dvA, dom_dvB);
fprintf('  omega error: A %.2f Hz, B %.2f Hz\n', dom_wA, dom_wB);

figure('Name','Oscillation spectra comparison');
subplot(2,2,1)
plot(fSpec, PA_e, 'LineWidth', 1.0); hold on
plot(fSpec, PB_e, 'LineWidth', 1.0);
xlim([0 40]); grid on
xlabel('frequency [Hz]');
ylabel('amp [deg]');
legend('qA err','qB err');
title('Joint error spectra');

subplot(2,2,2)
plot(fSpec, PA_v, 'LineWidth', 1.0); hold on
plot(fSpec, PB_v, 'LineWidth', 1.0);
xlim([0 40]); grid on
xlabel('frequency [Hz]');
ylabel('amp [V]');
legend('VmA','VmB');
title('Voltage spectra');

subplot(2,2,3)
plot(fSpec, PA_dv, 'LineWidth', 1.0); hold on
plot(fSpec, PB_dv, 'LineWidth', 1.0);
xlim([0 40]); grid on
xlabel('frequency [Hz]');
ylabel('amp [V/sample]');
legend('\Delta VmA','\Delta VmB');
title('dV spectra');

subplot(2,2,4)
plot(fSpec, PA_we, 'LineWidth', 1.0); hold on
plot(fSpec, PB_we, 'LineWidth', 1.0);
xlim([0 40]); grid on
xlabel('frequency [Hz]');
ylabel('amp [rad/s]');
legend('\omega mismatch A','\omega mismatch B');
title('\omega_{hat} - smooth derivative spectra');

%% LOCAL FUNCTIONS
function y = local_rms(x)
    x = x(:);
    x = x(isfinite(x));
    if isempty(x)
        y = NaN;
    else
        y = sqrt(mean(x.^2));
    end
end

function [f, P1] = one_sided_amp_spectrum(x, Fs)
    x = x(:);
    x = x(isfinite(x));
    N = numel(x);
    if N < 2
        f = 0;
        P1 = 0;
        return;
    end
    Y = fft(x);
    P2 = abs(Y/N);
    P1 = P2(1:floor(N/2)+1);
    if numel(P1) > 2
        P1(2:end-1) = 2*P1(2:end-1);
    end
    f = Fs*(0:floor(N/2))/N;
end

function fd = dominant_frequency(f, P, fmin)
    idx = f > fmin;
    if ~any(idx)
        fd = NaN;
        return;
    end
    ii = find(idx);
    [~,jj] = max(P(idx));
    fd = f(ii(jj));
end
