% Set motorIndex to 0 or 1 before running. The original loads were commented out.
if ~exist('motorIndex','var'), motorIndex = 0; end
assert(isscalar(motorIndex) && ismember(motorIndex,[0 1]), 'Choose motor 0 or 1.');
sweeps = {'sweeping_motor0_best_one.mat','sweeping_motor1_best.mat'};
load(fullfile(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'identification'), sweeps{motorIndex+1}), 'data');

% Extract data from the loaded matrix
t = data(1,:)';         % Time vector
u = data(2,:)';         % Input voltage vector
theta = -data(4,:)';    % Measured position (angle). Sign inverted to match standard convention
Ts = t(2) - t(1);       % Sampling time

%% 2. COMPUTING THE SPEED FROM ENCODER DATA (Smoothing + Derivative)
% We use the "sgolay" (Savitzky-Golay) filter, which fits local polynomials.
% This is excellent for position data as it smooths quantization noise without 
% significantly delaying or dampening the true peaks of the signal.
window_len = 71; % Must be ODD. Increase it if the speed is still too noisy
theta_smooth = smoothdata(theta, 'sgolay', window_len);

% Speed calculation using numerical gradient
omega = gradient(theta_smooth, Ts);

% Plot the raw and processed data for visual inspection
figure('Name', 'Raw Data Inspection');
subplot(2, 1, 1);
plot(t, u); 
title("Input Voltage [V]");
grid on;

subplot(2, 1, 2);
plot(t, theta); 
title("Measured Angle [rad]");
grid on;

figure('Name', 'Computed Speed');
plot(t, omega);
title("Computed Speed [rad/s]");
grid on;

%% 3. SINESWEEP CONFIGURATION
% Define the exact frequencies, amplitudes, and durations used in the experiment
freqs = [0.5 1 2 3 3.1 3.2 3.3 3.4 3.5 3.6 3.7 3.8 3.9 4 5 6 8 10];
amps  = [1.2 2.3 4 4 4 4 5 4 4 5 5 5 5 5 5 8 8 8];
nPeriods = [10 10 10 10 10 10 10 10 10 10 10 10 10 10 12 12 15 20];
pause_time = 5; % Pause between frequencies in seconds

Nd = length(freqs);
mag_exp = zeros(Nd, 1); % Pre-allocate magnitude array
ph_exp = zeros(Nd, 1);  % Pre-allocate phase array

%% 4. DATA EXTRACTION & IDENTIFICATION
current_time = t(1); % Initialize the tracking time

for i = 1:Nd
    f0 = freqs(i);
    T0 = 1 / f0; % Period of the current frequency
    burst_duration = nPeriods(i) * T0;
    
    % Theoretical start and end time of the current frequency burst
    t_start_burst = current_time;
    t_end_burst = t_start_burst + burst_duration;
    
    % TRUNCATION: We discard the first 2 periods (to avoid transient dynamics) 
    % and the last period (to avoid edge effects near the pause)
    t_fit_start = t_start_burst + 2 * T0;
    t_fit_end   = t_end_burst - 1 * T0;
    
    % Find the logical indices corresponding to our clean time window
    idx = (t >= t_fit_start) & (t <= t_fit_end);
    
    tt = t(idx);
    uu = u(idx);
    yy = theta(idx); % We are identifying the Position Transfer Function
    
    % Safety check: ensure we have enough data points in the window
    if isempty(tt) || (tt(end) - tt(1) < T0)
        warning('Window too short for %.2f Hz. Skipping this frequency.', f0);
        mag_exp(i) = NaN; ph_exp(i) = NaN;
    else
        % LOCAL DETRENDING: Removes any static offset and linear drift (trending) 
        % that accumulated over time, ensuring the signal oscillates around zero.
        yy = detrend(yy, 1); 
        
        % LEAST SQUARES FIT: We fit the input and output to pure sine and cosine waves.
        % This effectively acts as a highly selective bandpass filter at exactly f0.
        w0 = 2 * pi * f0;
        Phi = [sin(w0*tt), cos(w0*tt), ones(size(tt))]; % Regressor matrix
        
        xu = Phi \ uu; % Fit parameters for Input
        xy = Phi \ yy; % Fit parameters for Output
        
        % Calculate amplitudes from sine/cosine coefficients
        Au = sqrt(xu(1)^2 + xu(2)^2);
        Ay = sqrt(xy(1)^2 + xy(2)^2);
        
        % Calculate phases from sine/cosine coefficients
        phi_u = atan2(xu(2), xu(1));
        phi_y = atan2(xy(2), xy(1));
        
        % Calculating the complex gain G(jw) = Output_Phasor / Input_Phasor
        Gk = (Ay / Au) * exp(1j * (phi_y - phi_u));
        
        mag_exp(i) = abs(Gk);
        ph_exp(i)  = angle(Gk);
    end
    
    % Update the time tracker for the next burst (including the 5-second pause)
    current_time = t_end_burst + pause_time;
end

%% 5. DATA CLEANING AND CONVERSION
valid_idx = ~isnan(mag_exp); % Filter out any NaN values from skipped frequencies
freqs_valid = freqs(valid_idx)';
mag_valid = mag_exp(valid_idx);

% unwrap() prevents phase jumps of 360 degrees (e.g., jumping from -179 to +179)
ph_valid = unwrap(ph_exp(valid_idx)) * 180 / pi; % Convert rad to deg
mag_db = 20 * log10(mag_valid); % Convert linear magnitude to Decibels (dB)

%% 6. PLOT EXPERIMENTAL BODE DIAGRAM
figure('Name', 'Experimental Bode', 'Color', 'black');

% --- Subplot Magnitude ---
subplot(2,1,1);
semilogx(freqs_valid * 2 * pi, mag_db, 'bo-', 'LineWidth', 1.5, 'MarkerSize', 6, 'MarkerFaceColor', 'b');
grid on;
title('Experimental Bode Diagram', 'Color', 'w');
ylabel('Magnitude [dB]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
xlim([min(freqs_valid)*2*pi, max(freqs_valid)*2*pi]);

% --- Subplot Phase ---
subplot(2,1,2);
semilogx(freqs_valid * 2 * pi, ph_valid, 'ro-', 'LineWidth', 1.5, 'MarkerSize', 6, 'MarkerFaceColor', 'r');
grid on;
xlabel('\omega [rad/s]', 'Color', 'w');
ylabel('Phase [deg]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
xlim([min(freqs_valid)*2*pi, max(freqs_valid)*2*pi]);

%% 7. FIRST ORDER MODEL FITTING (Without Delay)
% Define the "Truth Window" by discarding noisy frequencies at the extremes
discard_start = 1; % Number of frequencies to discard at the start (e.g., 0.5 Hz)
discard_end = 0;   % Number of frequencies to discard at the end

% Create logical indices for the valid fitting window
idx_fit = (1 + discard_start) : (length(freqs_valid) - discard_end);

% Create specific sub-vectors ONLY for the optimization routine
freqs_fit = freqs_valid(idx_fit);
mag_fit   = mag_valid(idx_fit);
ph_fit    = ph_valid(idx_fit);

% Convert fitting frequencies to rad/s
w_fit = freqs_fit * 2 * pi;

% Reconstruct the experimental complex response G(jw) for fitting data
G_exp_complex_fit = mag_fit .* exp(1j * ph_fit * pi / 180);

% Define the cost function (Sum of Squared Errors in complex domain)
% For Position: Gp(jw) = K / (jw * (jw*tau + 1))
% p(1) = K, p(2) = tau
cost_function_pos = @(p) sum( abs(G_exp_complex_fit - (p(1) ./ (1j * w_fit .* (1j * w_fit * p(2) + 1)))).^2 );

% Initial guess based on previous analytical estimates
initial_guess = [1.7, 0.05]; % [K, tau]

% Run the unconstrained nonlinear optimization
optim_options = optimset('Display', 'off');
opt_params = fminsearch(cost_function_pos, initial_guess, optim_options);

K_opt = opt_params(1);
tau_opt = opt_params(2);

fprintf('\n=== BODE IDENTIFICATION RESULTS (NO DELAY) ===\n');
fprintf('Optimal K   = %.4f\n', K_opt);
fprintf('Optimal tau = %.4f s\n', tau_opt);
fprintf('Note: The first %d and the last %d frequencies were ignored in this fit.\n', discard_start, discard_end);

%% 8. PLOT COMPARISON: EXPERIMENTAL vs MODEL (No Delay)
w_valid = freqs_valid * 2 * pi;

% Create the continuous LTI model for generating theoretical curves
s = tf('s');
G_model = K_opt / (s * (tau_opt * s + 1));

% --- DOUBLE RMSE CALCULATION (Global vs Fit Window) ---
% 1. Global RMSE (Evaluating over ALL experimental points)
[mag_mod_all, ph_mod_all] = bode(G_model, w_valid);
mag_mod_all = squeeze(mag_mod_all);
ph_mod_all  = squeeze(ph_mod_all);

rmse_mag_global = sqrt(mean((20*log10(mag_valid) - 20*log10(mag_mod_all)).^2));
rmse_ph_global  = sqrt(mean((ph_valid - ph_mod_all).^2));

% 2. Local RMSE (Evaluating ONLY on points used for fitting)
mag_exp_fit = mag_valid(idx_fit);
ph_exp_fit  = ph_valid(idx_fit);
mag_mod_fit = mag_mod_all(idx_fit);
ph_mod_fit  = ph_mod_all(idx_fit);

rmse_mag_fit = sqrt(mean((20*log10(mag_exp_fit) - 20*log10(mag_mod_fit)).^2));
rmse_ph_fit  = sqrt(mean((ph_exp_fit - ph_mod_fit).^2));

fprintf('\n--- ERROR ANALYSIS (NO DELAY) ---\n');
fprintf('RMSE Local Fit (Bandwidth): Magnitude %.3f dB, Phase %.3f deg\n', rmse_mag_fit, rmse_ph_fit);
fprintf('RMSE Global    (All freqs): Magnitude %.3f dB, Phase %.3f deg\n', rmse_mag_global, rmse_ph_global);

% Generate high-resolution frequency vector for smooth plotting
w_sim = logspace(log10(min(w_valid)*0.8), log10(max(w_valid)*1.2), 500);
[mag_sim_3d, ph_sim_3d] = bode(G_model, w_sim);

mag_sim = squeeze(mag_sim_3d);
ph_sim  = squeeze(ph_sim_3d);

% Plot figure
figure('Name', 'Model vs Experimental Validation', 'Color', 'black');

% --- Subplot Magnitude (dB) ---
subplot(2,1,1);
semilogx(w_valid, 20*log10(mag_valid), 'bo', 'MarkerSize', 7, 'LineWidth', 1.5); hold on;
semilogx(w_sim, 20*log10(mag_sim), 'r-', 'LineWidth', 2);
grid on;
title(sprintf('Bode Magnitude | Model K = %.3f, \\tau = %.4f s', K_opt, tau_opt), 'Color', 'w');
ylabel('Magnitude [dB]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
legend('Experimental Data', 'Identified Model', 'Location', 'southwest', 'TextColor', 'w');
xlim([min(w_sim), max(w_sim)]);

% --- Subplot Phase (deg) ---
subplot(2,1,2);
semilogx(w_valid, ph_valid, 'bo', 'MarkerSize', 7, 'LineWidth', 1.5); hold on;
semilogx(w_sim, ph_sim, 'r-', 'LineWidth', 2);
grid on;
xlabel('\omega [rad/s]', 'Color', 'w');
ylabel('Phase [deg]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
legend('Experimental Data', 'Identified Model', 'Location', 'southwest', 'TextColor', 'w');
xlim([min(w_sim), max(w_sim)]);

%% 9. ADDING DELAY - FIRST ORDER MODEL FITTING
discard_start = 1; % E.g., discard 0.5 Hz due to high non-linear static friction
discard_end = 0;   

% Re-create indices for the new subset
idx_fit = (1 + discard_start) : (length(freqs_valid) - discard_end);

freqs_fit = freqs_valid(idx_fit);
mag_fit   = mag_valid(idx_fit);
ph_fit    = ph_valid(idx_fit);
w_fit = freqs_fit * 2 * pi;

% Reconstruct complex response
G_exp_complex_fit = mag_fit .* exp(1j * ph_fit * pi / 180);

% Define cost function WITH transport delay (pure time delay)
% p(1)=K, p(2)=tau, p(3)=delay (theta)
% Transfer function: Gp(jw) = (K * exp(-jw*delay)) / (jw * (jw*tau + 1))
cost_function_delay = @(p) sum( abs(G_exp_complex_fit - ...
    ( (p(1) * exp(-1j * w_fit * 0.002)) ./ (1j * w_fit .* (1j * w_fit * p(2) + 1)) ) ).^2 );

% Run Optimization
optim_options = optimset('Display', 'off', 'MaxFunEvals', 1000, 'MaxIter', 1000);
initial_guess_delay = [1.7, 0.05, 0.002]; % Assuming delay is close to sample time Ts
opt_params_delay = fminsearch(cost_function_delay, initial_guess_delay, optim_options);

% Extract optimized parameters
K_opt = opt_params_delay(1);
tau_opt = opt_params_delay(2);
delay_opt = opt_params_delay(3);

fprintf('\n=== BODE IDENTIFICATION RESULTS (WITH DELAY) ===\n');
fprintf('Optimal K     = %.4f\n', K_opt);
fprintf('Optimal tau   = %.4f s\n', tau_opt);
fprintf('Optimal delay = %.6f s (%.2f ms)\n', delay_opt, delay_opt*1000);

%% 10. PLOT COMPARISON AND RMSE ANALYSIS (Model with Delay)
w_valid = freqs_valid * 2 * pi;

% --- CALCULATE MODEL RESPONSE AND ERROR ---
% Compute complex response exactly at experimental frequencies
G_mod_pts = (K_opt * exp(-1j * w_valid * delay_opt)) ./ (1j * w_valid .* (1j * w_valid * tau_opt + 1));

mag_mod_db_pts = 20*log10(abs(G_mod_pts));
ph_mod_deg_pts = angle(G_mod_pts) * 180 / pi;

% 1. Global RMSE (All points)
rmse_mag_global = sqrt(mean((20*log10(mag_valid) - mag_mod_db_pts).^2));
rmse_ph_global  = sqrt(mean((ph_valid - ph_mod_deg_pts).^2));

% 2. Local RMSE (Only fitted points)
rmse_mag_local = sqrt(mean((20*log10(mag_valid(idx_fit)) - mag_mod_db_pts(idx_fit)).^2));
rmse_ph_local  = sqrt(mean((ph_valid(idx_fit) - ph_mod_deg_pts(idx_fit)).^2));

fprintf('\n=== ERROR ANALYSIS (WITH DELAY) ===\n');
fprintf('LOCAL  (Fit Window) -> Magnitude: %.4f dB, Phase: %.4f deg\n', rmse_mag_local, rmse_ph_local);
fprintf('GLOBAL (All freqs)  -> Magnitude: %.4f dB, Phase: %.4f deg\n', rmse_mag_global, rmse_ph_global);

% --- GENERATE PLOT CURVES ---
w_sim = logspace(log10(min(w_valid)*0.8), log10(max(w_valid)*1.2), 500);
G_mod_sim = (K_opt * exp(-1j * w_sim * delay_opt)) ./ (1j * w_sim .* (1j * w_sim * tau_opt + 1));
mag_sim_db = 20*log10(abs(G_mod_sim));
ph_sim_deg = angle(G_mod_sim) * 180 / pi;

% --- PLOT ---
figure('Name', 'Model Validation with Delay', 'Color', 'black');

% Subplot Magnitude
subplot(2,1,1);
semilogx(w_valid, 20*log10(mag_valid), 'bo', 'MarkerSize', 7, 'LineWidth', 1.5); hold on;
semilogx(w_sim, mag_sim_db, 'r-', 'LineWidth', 2);
grid on;
title(sprintf('Magnitude (Local RMSE: %.3f dB) | K=%.3f, \\tau=%.4f', rmse_mag_local, K_opt, tau_opt), 'Color', 'w');
ylabel('Magnitude [dB]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
legend('Experimental Data', 'Model with Delay', 'Location', 'southwest', 'TextColor', 'w');

% Subplot Phase
subplot(2,1,2);
semilogx(w_valid, ph_valid, 'bo', 'MarkerSize', 7, 'LineWidth', 1.5); hold on;
semilogx(w_sim, ph_sim_deg, 'r-', 'LineWidth', 2);
grid on;
title(sprintf('Phase (Local RMSE: %.3f deg) | Delay=%.2f ms', rmse_ph_local, delay_opt*1000), 'Color', 'w');
xlabel('\omega [rad/s]', 'Color', 'w');
ylabel('Phase [deg]', 'Color', 'w');
set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.3 0.3 0.3]);
legend('Experimental Data', 'Model with Delay', 'Location', 'southwest', 'TextColor', 'w');
