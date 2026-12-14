clear; clc; close all;

%% IDENTIFIED MODEL
K = 1.704;
tau = 0.0511;
% Nominal model:
%K = 1.528072828084565;
%tau = 0.042722926064136;
Ghat = tf(K,[tau 1]);

%% DATASET DEFINITION
% {filename, f_Hz, t_start, t_end}

datasets1 = {
    'motor1_sine_0.2Hz.mat',  0.2,  12,  59;
    'motor1_sine_0.5Hz.mat',  0.5,   0,  45;
    'motor1_sine_1Hz.mat',    1.0,  16,  49;
    'motor1_sine_2Hz.mat',    2.0,  23,  33;
    'motor1_sine_3Hz.mat',    3.0,  10.0, 19.3;
    'motor1_sine_4Hz.mat',    4.0,  0.5, 8.5;

    %'motor1_sinesweep.mat',   3.0, 220, 230;
    %'motor1_sinesweep.mat',   4.0, 257, 280;
    'motor1_sinesweep.mat',   5.0, 337, 346;   % <-- adjust if needed
    'motor1_sinesweep.mat',   6.0, 354, 357;
    'motor1_sinesweep.mat',   8.0, 365, 368;
};

datasets0 = {
    %'motor0_sinesweep.mat', 0.2, 106, 176;
	'motor0_sinesweep.mat', 0.5, 178, 212;
    'motor0_sinesweep.mat', 1.0, 214, 253;
    'motor0_sinesweep.mat', 2.0, 254, 265;
    'motor0_sinesweep.mat', 3.0, 266, 276;
    'motor0_sinesweep.mat', 4.0, 278, 289;   
    'motor0_sinesweep.mat', 6.0, 291, 294;
    'motor0_sine_1V_10hz.mat', 1.592, 0.1, 5;
    'motor0_1V_15hz.mat', 2.387, 0.1, 5;
};

datasets = datasets0; % choose motor

Nd = size(datasets,1);

f_est   = zeros(Nd,1);
w_est   = zeros(Nd,1);
G_exp   = zeros(Nd,1);
Au_vec  = zeros(Nd,1);
Ay_vec  = zeros(Nd,1);
file_used = strings(Nd,1);

%% LOOP
for k = 1:Nd

    fname = datasets{k,1};
    f0    = datasets{k,2};
    t1    = datasets{k,3};
    t2    = datasets{k,4};

    T0 = 1/f0;

    % trim window: discard first 3 periods and last 1 period
    t_fit_start = t1 + 3*T0;
    t_fit_end   = t2 - 1*T0;

    if t_fit_end <= t_fit_start
        warning('Window too short after trimming for %.2f Hz',f0);
        G_exp(k) = NaN;
        continue
    end

    S = load(fullfile(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'identification'), fname), 'data');
    data = S.data;

    t = data(1,:)';
    u = data(2,:)';
    theta = -1*data(4,:)';

    Ts = t(2)-t(1);

    theta_s = smoothdata(theta,'sgolay',71);
    omega = gradient(theta_s,Ts);

    idx = (t >= t_fit_start) & (t <= t_fit_end);

    tt = t(idx);
    uu = detrend(u(idx),0);
    yy = detrend(omega(idx),0);

    if numel(tt) < 20
        warning('Too few samples in %s for %.2f Hz',fname,f0);
        G_exp(k) = NaN;
        continue
    end

    w0 = 2*pi*f0;

    Phi = [sin(w0*tt), cos(w0*tt), ones(size(tt))];

    xu = Phi \ uu;
    xy = Phi \ yy;

    au = xu(1); bu = xu(2);
    ay = xy(1); by = xy(2);

    Au = sqrt(au^2 + bu^2);
    Ay = sqrt(ay^2 + by^2);

    phiu = atan2(bu,au);
    phiy = atan2(by,ay);

    Gk = (Ay/Au) * exp(1j*(phiy - phiu));

    f_est(k) = f0;
    w_est(k) = w0;
    G_exp(k) = Gk;
    Au_vec(k) = Au;
    Ay_vec(k) = Ay;
    file_used(k) = string(fname);
end

%% CLEAN + SORT
valid = ~isnan(G_exp);
f_est = f_est(valid);
w_est = w_est(valid);
G_exp = G_exp(valid);
Au_vec = Au_vec(valid);
Ay_vec = Ay_vec(valid);
file_used = file_used(valid);

[f_est,idxs] = sort(f_est);
w_est = w_est(idxs);
G_exp = G_exp(idxs);
Au_vec = Au_vec(idxs);
Ay_vec = Ay_vec(idxs);
file_used = file_used(idxs);

%% MODEL RESPONSE
G_mod = squeeze(freqresp(Ghat,w_est));

mag_exp_db = 20*log10(abs(G_exp));
mag_mod_db = 20*log10(abs(G_mod));

ph_exp_deg = unwrap(angle(G_exp))*180/pi;
ph_mod_deg = unwrap(angle(G_mod))*180/pi;

%% BODE MAG
figure;
semilogx(w_est,mag_exp_db,'bo','MarkerSize',8,'LineWidth',1.5); hold on;
semilogx(w_est,mag_mod_db,'r-','LineWidth',1.5);
grid on;
xlabel('\omega [rad/s]');
ylabel('Magnitude [dB]');
title('Stepped-sine Bode (trimmed windows)');
legend('Experimental','Model','Location','best');

%% BODE PHASE
figure;
semilogx(w_est,ph_exp_deg,'bo','MarkerSize',8,'LineWidth',1.5); hold on;
semilogx(w_est,ph_mod_deg,'r-','LineWidth',1.5);
grid on;
xlabel('\omega [rad/s]');
ylabel('Phase [deg]');
title('Stepped-sine phase (trimmed windows)');
legend('Experimental','Model','Location','best');

%% TABLE
Results = table(file_used,f_est,w_est,Au_vec,Ay_vec,abs(G_exp),mag_exp_db,ph_exp_deg);
disp(Results);
