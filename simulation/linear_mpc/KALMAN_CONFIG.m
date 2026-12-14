%% kalman_config_jointspace_ss_regulator.m
% Kalman observer configuration for the existing jointspace_ss_regulator model.
%
% This script is intended to replace only the observer gains used in your
% existing Luenberger-style Simulink observer blocks.
%
% IMPORTANT IMPLEMENTATION CONVENTION
% Your Simulink observer block is the predictor/compact form:
%
%   xhat[k+1] = Ad*xhat[k] + Bd*u[k] + Ld*(y[k] - Cd*xhat[k])
%
% MATLAB dlqe returns the current-filter correction gain M for:
%
%   x[k|k]   = x[k|k-1] + M*(y[k] - C*x[k|k-1])
%   x[k+1|k] = A*x[k|k] + B*u[k]
%
% Therefore the gain to paste/use in your existing block is:
%
%   Ld = Ad*M
%
% NOT directly M.
%
% Data/sign conventions are NOT handled here. This config only defines the
% observer model/gains. Your Simulink model must still feed:
%   u = actual motor voltage [V]
%   y = measured joint angle [rad]
%
% Recommended use:
%   1) Set K0,tau0,K1,tau1 and sigma_a0,sigma_a1 below.
%   2) Run this script.
%   3) Run/open your Simulink model.
%   4) Existing observer blocks should use Ad,Bd,Cd,Dd,Ld for motor 0 and
%      Ad1,Bd1,Cd1,Dd1,Ld1 for motor 1.

%clearvars -except ans
%clc;

%% ================================================================
%  USER SETTINGS
%  ================================================================
Ts = 0.002;                 % sampling time [s]

% Identified motor models:
%   theta(s)/Vm(s) = K/(s*(tau*s + 1))
%
% Replace these if motor 0 and motor 1 have different identified values.
K0   = 1.69;                % motor 0 gain [rad/(s*V)]
tau0 = 0.046;               % motor 0 time constant [s]

K1   = 1.69;                % motor 1 gain [rad/(s*V)]
tau1 = 0.046;               % motor 1 time constant [s]

% Encoder quantization settings
counts_per_rev = 4096;
Delta_theta = 2*pi/counts_per_rev;     % one encoder count [rad]

% Measurement-noise covariance.
% Quantization-only model:
%   R = Delta_theta^2/12
%
% If you later measure static encoder variance, replace R0/R1 manually with
% the measured values in rad^2.
R0 = Delta_theta^2/12;
R1 = Delta_theta^2/12;

% Process-noise tuning via unknown acceleration disturbance.
%
% Continuous model:
%   xdot = A*x + B*u + G*w
%   G = [0; 1]
%
% w is an unknown angular acceleration disturbance [rad/s^2].
% sigma_a is the assumed standard deviation/intensity scale of this
% acceleration disturbance. Larger sigma_a => faster/noisier estimate.
%
% Suggested first sweep:
%   20, 50, 100, 200
sigma = 10;
sigma_a0 = sigma;              % motor 0 acceleration disturbance scale [rad/s^2]
sigma_a1 = sigma;              % motor 1 acceleration disturbance scale [rad/s^2]

%% ================================================================
%  MOTOR 0 KALMAN OBSERVER MATRICES
%  ================================================================

[A0c,B0c,C0,D0c,G0c] = local_motor_model(K0,tau0);

[Ad,Bd,Gd0,Cd,Dd] = local_discretize_with_noise(A0c,B0c,C0,D0c,G0c,Ts);

Qc0 = sigma_a0^2;           % continuous acceleration-disturbance covariance
Qd0 = Gd0 * Qc0 * Gd0.';    % discrete process covariance for dlqe

% dlqe filter gain
[Mfilter0,Ppred0,Zfilt0,est_poles0] = dlqe(Ad, eye(2), Cd, Qd0, R0);

% Predictor/compact gain used by your Simulink block
Ld = Ad * Mfilter0;

% Also expose explicit motor-0 variables if you prefer these names
Ad0 = Ad;
Bd0 = Bd;
Cd0 = Cd;
Dd0 = Dd;
Ld0 = Ld;

%% ================================================================
%  MOTOR 1 KALMAN OBSERVER MATRICES
%  ================================================================

[A1c,B1c,C1,D1c,G1c] = local_motor_model(K1,tau1);

[Ad1,Bd1,Gd1,Cd1,Dd1] = local_discretize_with_noise(A1c,B1c,C1,D1c,G1c,Ts);

Qc1 = sigma_a1^2;
Qd1 = Gd1 * Qc1 * Gd1.';

[Mfilter1,Ppred1,Zfilt1,est_poles1] = dlqe(Ad1, eye(2), Cd1, Qd1, R1);

Ld1 = Ad1 * Mfilter1;

%% ================================================================
%  PRINT SUMMARY
%  ================================================================

fprintf('\n============================================================\n');
fprintf('Kalman observer config for jointspace_ss_regulator\n');
fprintf('Observer form used in Simulink:\n');
fprintf('  xhat[k+1] = Ad*xhat[k] + Bd*u[k] + Ld*(y[k] - Cd*xhat[k])\n');
fprintf('Gain convention:\n');
fprintf('  dlqe gives Mfilter; Simulink predictor block uses Ld = Ad*Mfilter\n');
fprintf('============================================================\n\n');

local_print_motor_summary(0,K0,tau0,R0,sigma_a0,Qd0,Mfilter0,Ld,est_poles0,Ad,Bd,Cd);
local_print_motor_summary(1,K1,tau1,R1,sigma_a1,Qd1,Mfilter1,Ld1,est_poles1,Ad1,Bd1,Cd1);

fprintf('\nVariables assigned for Simulink:\n');
fprintf('  Motor 0 legacy names: Ad, Bd, Cd, Dd, Ld\n');
fprintf('  Motor 0 explicit:     Ad0, Bd0, Cd0, Dd0, Ld0\n');
fprintf('  Motor 1:              Ad1, Bd1, Cd1, Dd1, Ld1\n');
fprintf('\nCopy/check Ld values:\n');
fprintf('  Ld  = [%.12g; %.12g]\n', Ld(1), Ld(2));
fprintf('  Ld1 = [%.12g; %.12g]\n', Ld1(1), Ld1(2));
fprintf('\n');

%% ================================================================
%  LOCAL FUNCTIONS
%  ================================================================

function [A,B,C,D,G] = local_motor_model(K,tau)
    A = [0, 1;
         0, -1/tau];

    B = [0;
         K/tau];

    C = [1, 0];

    D = 0;

    % Unknown angular acceleration disturbance:
    %   omega_dot = ... + w
    G = [0;
         1];
end

function [Ad,Bd,Gd,Cd,Dd] = local_discretize_with_noise(A,B,C,D,G,Ts)
    % Discretize plant input and disturbance input together:
    %
    %   xdot = A*x + B*u + G*w
    %
    % sysd.B(:,1) is Bd for voltage input.
    % sysd.B(:,2) is Gd for acceleration-disturbance input.
    sysc_aug = ss(A, [B G], C, [D 0]);
    sysd_aug = c2d(sysc_aug, Ts);

    Ad = sysd_aug.A;
    Bd = sysd_aug.B(:,1);
    Gd = sysd_aug.B(:,2);
    Cd = sysd_aug.C;
    Dd = sysd_aug.D(:,1);
end

function local_print_motor_summary(idx,K,tau,R,sigma_a,Qd,Mfilter,Lblock,poles,Ad,Bd,Cd)
    fprintf('--- Motor %d ---\n', idx);
    fprintf('K                 = %.8g\n', K);
    fprintf('tau               = %.8g s\n', tau);
    fprintf('R                 = %.8e rad^2\n', R);
    fprintf('sqrt(R)           = %.8e rad = %.6g deg\n', sqrt(R), rad2deg(sqrt(R)));
    fprintf('sigma_a           = %.8g rad/s^2\n', sigma_a);
    fprintf('Qd                =\n');
    disp(Qd);
    fprintf('Mfilter from dlqe  = [%.12g; %.12g]\n', Mfilter(1), Mfilter(2));
    fprintf('Lblock = Ad*Mfilter = [%.12g; %.12g]\n', Lblock(1), Lblock(2));
    fprintf('Estimator poles    = %.8g%+.8gi, %.8g%+.8gi\n', ...
        real(poles(1)), imag(poles(1)), real(poles(2)), imag(poles(2)));
    fprintf('Ad =\n'); disp(Ad);
    fprintf('Bd =\n'); disp(Bd);
    fprintf('Cd =\n'); disp(Cd);
    fprintf('\n');
end