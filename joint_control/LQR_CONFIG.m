%% LQR_KALMAN_CONFIG.m
% Discrete LQR + Kalman observer configuration for joint-space SS regulator

clearvars -except out logsout
clc

%% ============================================================
%  USER CHOICES
% ============================================================

Ts = 0.002;          % Sampling time [s]

% Identified motor models:
% G(s) = theta(s)/V(s) = Kplant / (s*(tau*s + 1))
Kplant_0 = 1.60;     % motor 0 gain, adjust from identification
tau_0    = 0.045;    % motor 0 time constant [s]

Kplant_1 = 1.60;     % motor 1 gain, adjust from identification
tau_1    = 0.045;    % motor 1 time constant [s]

% Encoder
Nenc = 4096;         % effective encoder counts/rev; use 16384 if 4x decoded
sigma_a = 10.0;       % Kalman acceleration/process noise intensity

% LQR design choices, Bryson-style
theta_max_deg = 10;  % acceptable position error scale [deg]
omega_max     = 5;   % acceptable speed scale [rad/s]
u_max         = 10;  % voltage scale [V]

%% ============================================================
%  CONTINUOUS-TIME STATE SPACE MODELS
%  x = [theta; omega]
%  theta_dot = omega
%  omega_dot = -(1/tau)*omega + (Kplant/tau)*u
% ============================================================

A0 = [0 1;
      0 -1/tau_0];

B0 = [0;
      Kplant_0/tau_0];

C0 = [1 0];
D0 = 0;

A1 = [0 1;
      0 -1/tau_1];

B1 = [0;
      Kplant_1/tau_1];

C1 = [1 0];
D1 = 0;

%% ============================================================
%  DISCRETIZATION
% ============================================================

sysc0 = ss(A0, B0, C0, D0);
sysc1 = ss(A1, B1, C1, D1);

sysd0 = c2d(sysc0, Ts, 'zoh');
sysd1 = c2d(sysc1, Ts, 'zoh');

Ad0 = sysd0.A;
Bd0 = sysd0.B;
Cd0 = sysd0.C;
Dd0 = sysd0.D;

Ad1 = sysd1.A;
Bd1 = sysd1.B;
Cd1 = sysd1.C;
Dd1 = sysd1.D;

%% ============================================================
%  KALMAN FILTER DESIGN
% ============================================================

dtheta = 2*pi/Nenc;
sigma_enc = dtheta/sqrt(12);
Rk = sigma_enc^2;

% Continuous acceleration disturbance:
% x_dot = A x + B u + G w_a
G = [0; 1];

Qc = sigma_a^2 * (G*G');

% Approximate discrete process covariance for acceleration noise
Qd = sigma_a^2 * [Ts^3/3, Ts^2/2;
                  Ts^2/2, Ts];

% Discrete Kalman gains
% System: x[k+1] = Ad x[k] + Bd u[k] + w
% Measurement: y[k] = Cd x[k] + v

[Ld0, P0, E0] = dlqe(Ad0, eye(2), Cd0, Qd, Rk);
[Ld1, P1, E1] = dlqe(Ad1, eye(2), Cd1, Qd, Rk);

% Names matching your existing observer block
Ad0_obs = Ad0;
Bd0_obs = Bd0;
Cd0_obs = Cd0;
Dd0_obs = Dd0;
Ld0_obs = Ld0;

Ad1_obs = Ad1;
Bd1_obs = Bd1;
Cd1_obs = Cd1;
Dd1_obs = Dd1;
Ld1_obs = Ld1;

%% ============================================================
%  LQR DESIGN
% ============================================================

theta_max = deg2rad(theta_max_deg);

Qlqr = diag([1/theta_max^2, 1/omega_max^2]);
Rlqr = 1/u_max^2;

Klqr0 = dlqr(Ad0, Bd0, Qlqr, Rlqr);
Klqr1 = dlqr(Ad1, Bd1, Qlqr, Rlqr);

% Reference scaling for unity DC gain from theta_ref to theta
Acl0 = Ad0 - Bd0*Klqr0;
Acl1 = Ad1 - Bd1*Klqr1;

Nr0 = 1 / (Cd0 * ((eye(2) - Acl0) \ Bd0));
Nr1 = 1 / (Cd1 * ((eye(2) - Acl1) \ Bd1));

% Individual scalar names for Simulink Gain blocks
k_theta_0 = Klqr0(1);
k_omega_0 = Klqr0(2);

k_theta_1 = Klqr1(1);
k_omega_1 = Klqr1(2);

%% ============================================================
%  SATURATION
% ============================================================

Vmax = 10;
Vmin = -10;

%% ============================================================
%  DISPLAY
% ============================================================

fprintf('\n================ LQR + KALMAN CONFIG ================\n');

fprintf('\nEncoder:\n');
fprintf('  Nenc        = %d counts/rev\n', Nenc);
fprintf('  sigma_enc   = %.4e rad\n', sigma_enc);
fprintf('  Rk          = %.4e rad^2\n', Rk);

fprintf('\nKalman:\n');
fprintf('  sigma_a     = %.4f\n', sigma_a);
fprintf('  Qd = \n');
disp(Qd);

fprintf('\nMotor 0 LQR:\n');
fprintf('  Klqr0       = [%.6f  %.6f]\n', Klqr0(1), Klqr0(2));
fprintf('  Nr0         = %.6f\n', Nr0);
fprintf('  eig(A-BK)   = \n');
disp(eig(Acl0));

fprintf('\nMotor 1 LQR:\n');
fprintf('  Klqr1       = [%.6f  %.6f]\n', Klqr1(1), Klqr1(2));
fprintf('  Nr1         = %.6f\n', Nr1);
fprintf('  eig(A-BK)   = \n');
disp(eig(Acl1));

fprintf('======================================================\n\n');