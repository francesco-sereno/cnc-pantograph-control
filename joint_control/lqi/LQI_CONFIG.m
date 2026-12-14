%% LQI trajectory design. Preserve original indexing of the two-input gain.
% Kalman observer and archived integral gain calculation.
%
% Simulink-facing variables:
%   Plant:                  Ad, Bd, Cd, Dd
%   Trajectory gains:       k_theta_0, k_omega_0, k_int_0 and motor 1 equivalents
%   Kalman observer:        Ld, l1, l2
%
% The Simulink implementation uses two independent SISO blocks. Run this
% same config for each identical motor block, or copy/rename the variables
% inside block masks if the two motors are identified separately.
%
% Motor model:
%   theta(s)/V(s) = Kplant/(s*(tau*s + 1))
%
% State definition:
%   x = [theta; omega]
%
% Commented baseline LQR convention:
%   u[k] = Nr*r[k] - k1*xhat_1[k] - k2*xhat_2[k]
%
% Observer convention:
%   xhat[k+1] = Ad*xhat[k] + Bd*u[k] + Ld*(y[k] - Cd*xhat[k])
%
% Kalman convention:
%   dlqe returns Mfilter for the current-filter correction form.
%   The predictor-form Simulink observer above uses Ld = Ad*Mfilter.

clearvars -except out logsout

%% User settings
Ts = 0.002;                 % sample time [s]

Kplant = 1.69;              % identified motor gain [rad/(s*V)]
tau    = 0.046;             % identified motor time constant [s]

counts_per_rev = 4096;      % encoder counts/rev; use 16384 if 4x decoded
sigma_a = 10;               % acceleration disturbance scale [rad/s^2]

% LQR Bryson-style design scales. These are tuning scales, not hard limits.
theta_max_deg = 10;         % acceptable position error scale [deg]
omega_max     = 5;          % acceptable velocity error scale [rad/s]
u_max_lqr     = 10;         % voltage scale used in LQR input penalty [V]

% Actual saturation limits for Simulink saturation blocks.
Vmax = 10;
Vmin = -10;

%% Continuous-time plant
Ac = [0, 1;
      0, -1/tau];

Bc = [0;
      Kplant/tau];

Cc = [1, 0];
Dc = 0;

% Unknown angular acceleration disturbance for Kalman tuning:
%   omega_dot = ... + w
Gc = [0;
      1];

%% Discretization
% Discretize the voltage input and acceleration-disturbance input together.
sysc_aug = ss(Ac, [Bc Gc], Cc, [Dc 0]);
sysd_aug = c2d(sysc_aug, Ts, 'zoh');

Ad = sysd_aug.A;
Bd = sysd_aug.B(:,1);
Gd = sysd_aug.B(:,2);
Cd = sysd_aug.C;
Dd = sysd_aug.D(:,1);

%% Kalman observer design
Delta_theta = 2*pi/counts_per_rev;
Rk = Delta_theta^2/12;      % encoder quantization variance [rad^2]

Qc = sigma_a^2;
Qd = Gd * Qc * Gd.';

% Qd is already a state covariance, so use G = eye(2) in dlqe.
[Mfilter, Ppred, Zfilt, est_poles] = dlqe(Ad, eye(2), Cd, Qd, Rk);

% Gain used by the predictor-form observer block in Simulink.
Ld = Ad * Mfilter;
l1 = Ld(1);
l2 = Ld(2);
% adjusted for traj tracking lqg slx format
Ld0 = Ld;
Ld1 = Ld;

%% LQR design
% theta_max = deg2rad(theta_max_deg);
% 
% Qlqr = diag([1/theta_max^2, 1/omega_max^2]);
% Rlqr = 1/u_max_lqr^2;
% 
% Klqr = dlqr(Ad, Bd, Qlqr, Rlqr);
% 
% % Exact scalar names used by the Simulink state-space regulator.
% %k1 = Klqr(1);
% %k2 = Klqr(2);
% % adjusted for traj tracking lqg slx format
% k_theta_0 = Klqr(1);
% k_omega_0 = Klqr(2);
% k_theta_1 = k_theta_0;
% k_omega_1 = k_omega_0;
% 
% Acl = Ad - Bd*Klqr;
% 
% % Reference scaling for constant theta reference tracking:
% %   u = Nr*r - Klqr*xhat
% Nr = 1 / (Cd * ((eye(2) - Acl) \ Bd));

%% ============================================================
%  LQI DESIGN (LQR with Integral Action)
% ============================================================
theta_max = deg2rad(theta_max_deg);

% We need to define an acceptable limit for the Integrator to wind up.
% E.g., An accumulated error of 5 degrees*seconds is unacceptable.
int_max = deg2rad(5); 

% Q matrix now has 3 weights: [Position, Velocity, Integral]
Qlqi = diag([1/theta_max^2, 1/omega_max^2, 1/int_max^2]);
Rlqi = 1/u_max_lqr^2;

% Use MATLAB's built-in lqi command!
Klqi0 = lqi(sysd_aug, Qlqi, Rlqi);
Klqi1 = lqi(sysd_aug, Qlqi, Rlqi);

% Individual scalar names for Simulink Gain blocks
% Motor 0
k_theta_0 = Klqi0(1);
k_omega_0 = Klqi0(2);
k_int_0   = Klqi0(3); % Historical linear index into the 2-by-3 gain matrix.

% Motor 1
k_theta_1 = Klqi1(1);
k_omega_1 = Klqi1(2);
k_int_1   = Klqi1(3);
