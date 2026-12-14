clear; close all; clc;

%% 1. LOAD AND PREPROCESS DATA

% Load the dataset (choose which one to use)

% MOTOR1 FILES
%load('motor1_13-step.mat') %Step resp, delta_t = 0-1.9 s
%load('square_motor1_17-Apr-2026_10-56-34.mat'); %Square wave, delta_t = 5.6-9.95 s
%load('triangle_motor1_17-Apr-2026_11-16-04.mat'); %Triangular wave, delta_t = 5.33-10.33 s
%load('fmax_5Hz.mat') %Chirp signal, delta_t = 0.5-5 s
%load ('motor1_sine_3Hz.mat') %Sine wave 3 Hz, delta_t = 0.5-4.5 s

% MOTOR0 FILES
load(fullfile(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'identification'), 'square_motor0_17-Apr-2026_11-09-57.mat'), 'data') %Square wave, delta_t = 6.03-10.36 s
%load('triangle_motor0_17-Apr-2026_11-20-24') %Triangular wave, delta_t = 5.373-10.373 s


% Extract data arrays
t = data(1,:)';         % Time vector
u = data(2,:)';         % Input voltage vector
theta = -data(4,:)';    % Measured position (inverted sign to match conventions)
%theta = -2*pi/4096*data(3,:)';
omega = -data(5,:)';    % Speed derived from measured position

Ts = t(2) - t(1);       % Sampling time

%% 2. CHOOSE VALIDATION WINDOW
% Select a specific time window to exclude transients and edge effects
t_begin = 6.03;
t_end   = 10.36;

% Create logical mask and extract validation data
idx = (t >= t_begin) & (t <= t_end);
t_v = t(idx);
u_v = u(idx);
theta_v = theta(idx);

% Reset time origin to 0 for simulation stability
t_v = t_v - t_v(1);

%% 3. IDENTIFIED MODEL PARAMETERS
% Insert the optimal parameters found from your Bode fitting (with delay)
K_hat = 1.696;      % Static gain
tau_hat = 0.0456;    % Time constant [s]
delay_hat = 0.00144; % Pure time delay [s]

%% 4. SPEED ESTIMATE FROM MEASURED POSITION
% We recompute the speed using the Savitzky-Golay filter to ensure consistency
% with the identification workflow used in the frequency domain.
theta_v_smooth = smoothdata(theta_v, 'sgolay', 71);
omega_v = gradient(theta_v_smooth, Ts);

%% 5. DETRENDED POSITION FOR FAIR COMPARISON
% We remove the linear trend (constant velocity drift) to evaluate how well 
% the model captures the oscillatory/dynamic behavior, ignoring static offsets.
theta_v_detrended = detrend(theta_v, 1);
theta_v_detrended = theta_v_detrended - theta_v_detrended(1); % Anchor start to 0

%% 6. SPEED MODEL SIMULATION (With Delay)
% First-order state space for speed: G(s) = K / (tau*s + 1)
A1 = -1/tau_hat;
B1 =  K_hat/tau_hat;
C1 =  1;
D1 =  0;

% We use the 'InputDelay' property. lsim will automatically shift the input u_v 
% by delay_hat seconds before applying it to the state equations.
Ghat_speed_ss = ss(A1, B1, C1, D1, 'InputDelay', delay_hat);

% Simulate using initial condition
omega0 = omega_v(1);
omega_sim = lsim(Ghat_speed_ss, u_v, t_v, omega0);

%% 7. POSITION MODEL SIMULATION (With Delay)
% Second-order state space for position (integrator added): G(s) = K / [s(tau*s + 1)]
A2 = [0 1; 
      0 -1/tau_hat];
B2 = [0; 
      K_hat/tau_hat];
C2 = [1 0];
D2 = 0;

Ghat_pos_ss = ss(A2, B2, C2, D2, 'InputDelay', delay_hat);

% Simulate using initial conditions for both position and speed
x0 = [theta_v(1); omega_v(1)];
theta_sim = lsim(Ghat_pos_ss, u_v, t_v, x0);

% Detrend the simulated position identically to the real data for a fair comparison
theta_sim_detrended = detrend(theta_sim, 1);
theta_sim_detrended = theta_sim_detrended - theta_sim_detrended(1);

%% 8. ---- VALIDATION METRICS ----

% --- Speed Metrics ---
err_w  = omega_v - omega_sim;
rmse_w = sqrt(mean(err_w.^2));       % Root Mean Square Error
mae_w  = mean(abs(err_w));           % Mean Absolute Error
fit_w  = 100 * (1 - norm(err_w) / norm(omega_v - mean(omega_v))); % NRMSE Fit (%)
corr_w = corr(omega_v, omega_sim);   % Pearson Correlation
vaf_w  = max(0, 100 * (1 - var(err_w) / var(omega_v)));           % Variance Accounted For (%)

% --- Raw Position Metrics ---
err_th  = theta_v - theta_sim;
rmse_th = sqrt(mean(err_th.^2));
mae_th  = mean(abs(err_th));
fit_th  = 100 * (1 - norm(err_th) / norm(theta_v - mean(theta_v)));
corr_th = corr(theta_v, theta_sim);
vaf_th  = max(0, 100 * (1 - var(err_th) / var(theta_v)));

% --- Detrended Position Metrics (Best for evaluating dynamics) ---
err_thd  = theta_v_detrended - theta_sim_detrended;
rmse_thd = sqrt(mean(err_thd.^2));
mae_thd  = mean(abs(err_thd));
fit_thd  = 100 * (1 - norm(err_thd) / norm(theta_v_detrended - mean(theta_v_detrended)));
corr_thd = corr(theta_v_detrended, theta_sim_detrended);
vaf_thd  = max(0, 100 * (1 - var(err_thd) / var(theta_v_detrended)));

%% 9. ---- METRICS TABLE ----
% Compact table to display all results in the Command Window
Metrics = table( ...
    rmse_w, mae_w, fit_w, corr_w, vaf_w, ...
    rmse_th, mae_th, fit_th, corr_th, vaf_th, ...
    rmse_thd, mae_thd, fit_thd, corr_thd, vaf_thd, ...
    'VariableNames', { ...
    'RMSE_Spd','MAE_Spd','Fit_Spd_pct','Corr_Spd','VAF_Spd_pct', ...
    'RMSE_Pos_Raw','MAE_Pos_Raw','Fit_Pos_Raw_pct','Corr_Pos_Raw','VAF_Pos_Raw_pct', ...
    'RMSE_Pos_Detr','MAE_Pos_Detr','Fit_Pos_Detr_pct','Corr_Pos_Detr','VAF_Pos_Detr_pct' ...
    });

disp('=== TIME-DOMAIN VALIDATION RESULTS ===');
disp(Metrics);

%% 10. ---- PLOTS ----

% Formatting configuration for professional plots
line_width = 1.5;

% --- Figure 1: Speed Validation ---
figure('Name', 'Speed Validation', 'Color', 'k', 'Position', [100, 100, 800, 600]);

subplot(2,1,1);
plot(t_v, omega_v, 'b', 'LineWidth', line_width); hold on;
plot(t_v, omega_sim, 'r--', 'LineWidth', line_width);
grid on;
xlabel('Time [s]'); ylabel('\omega [rad/s]');
title(sprintf('Speed Tracking | VAF = %.2f%%, Fit = %.2f%%', vaf_w, fit_w));
legend('Measured Speed (Filtered)', 'Model Speed', 'Location', 'best');

subplot(2,1,2);
plot(t_v, err_w, 'k', 'LineWidth', 1.0);
grid on;
xlabel('Time [s]'); ylabel('Error [rad/s]');
title(sprintf('Speed Error (RMSE = %.4f)', rmse_w));

% --- Figure 2: Position Validation ---
figure('Name', 'Position Validation', 'Color', 'k', 'Position', [950, 100, 800, 800]);

subplot(3,1,1);
plot(t_v, theta_v, 'g', 'LineWidth', line_width); hold on;
plot(t_v, theta_sim, 'r--', 'LineWidth', line_width);
grid on;
xlabel('Time [s]'); ylabel('\theta [rad]');
title(sprintf('Raw Position | VAF = %.2f%%, Fit = %.2f%%', vaf_th, fit_th));
legend('Measured Angle', 'Model Angle', 'Location', 'best');

subplot(3,1,2);
plot(t_v, theta_v_detrended, 'b', 'LineWidth', line_width); hold on;
plot(t_v, theta_sim_detrended, 'r--', 'LineWidth', line_width);
grid on;
xlabel('Time [s]'); ylabel('\theta_d [rad]');
title(sprintf('Detrended Position | VAF = %.2f%%, Fit = %.2f%%', vaf_thd, fit_thd));
legend('Measured Detrended', 'Model Detrended', 'Location', 'best');

subplot(3,1,3);
plot(t_v, err_thd, 'k', 'LineWidth', 1.0);
grid on;
xlabel('Time [s]'); ylabel('Error [rad]');
title(sprintf('Detrended Position Error (RMSE = %.4f)', rmse_thd));
