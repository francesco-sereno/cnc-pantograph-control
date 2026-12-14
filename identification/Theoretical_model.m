clc
clear
close all

%% MAIN SRV02 PARAMETERS
Vnom = 6.0;         % Motor nominal input voltage [V]
Rm = 2.6;           % Motor armature resistance [ohm]
Lm = 0.18e-3;       % Motor armature inductance [H]
kt = 7.68e-3;       % Motor current-torque constant [N*m/A]
km = 7.68e-3;       % Motor back-emf constant [V*s/rad]
Kg = 70;            % High-gear total gear ratio
eta_m = 0.69;       % Motor efficiency
eta_g = 0.9;        % Gearbox efficiency
Jm_rotor = 3.9e-7;  % Rotor moment of inertia [kg*m^2]
Jtach = 7.06e-8;    % Tachometer moment of inertia [kg*m^2]
Jeq_m = 2.087e-3;   % High-gear equivalent moment of inertia without external load [kg*m^2]
Beq = 0.015;        % High-gear Equivalent viscous damping coefficient [N*m/(rad/s)]
f_max = 50;         % Maximum input voltage frequency [Hz]
I_max = 1;          % Maximum input current [A]
omega_max = 628.3;  % Maximum motor speed [rad/s]

%% MAIN CNC PARAMETERS
Mlk = 0.335;        % Mass of four-bar linkages [kg]
Mb = 0.065;         % Mass of single link [kg]
Lb = 0.127;         % Length of link [m]
Jb_og = 8.74e-5;    % Link moment of inertia about cog. [kg*m^2]
Jb_piv = 4.41e-4;   % Link moment of inertia about pivot. [kg*m^2]
Jeq_linkage = 1.49e-3; % Equivalent moment of inertia of 4-bar linkage. [kg*m^2]
Jeq = 3.59e-3;     % Equivalent moment of inertia of 4-bar linkage including motor inertia. [kg*m^2]

%% THEORETICAL 1ST ORDER MODEL, NEGLECTING THE EFFECT OF THE INDUCTANCE (Lm = 0)
% Coefficients
a = eta_g * Kg * eta_m * kt / Rm;
b = a * Kg * km;
K = a/(b + Beq);        % Static gain
tau = Jeq/(b + Beq);    % Time constant

% Transfer Function of the position w.r.t input tension
s = tf('s');
G = K / (s * (tau * s + 1));

%% Bode Diagram
figure;
margin(G);
grid on;
title('Bode Diagram');

%% THEORETICAL 2ND ORDER MODEL
% Coefficients
K = (Kg * km + (Beq * Rm)/(eta_g * Kg * eta_m * kt))^(-1);
wn_2 = (eta_g * Kg^2 * eta_m * kt * km + Beq * Rm)/(Jeq * Lm);
damping = (Jeq * Rm + Beq * Lm)/(2 * Jeq * Lm * sqrt(wn_2));

% Transfer Function of the position w.r.t input tension
s = tf('s');
G = (K * wn_2) / (s^2 + 2 * damping * sqrt(wn_2) * s + wn_2);

p_1 = sqrt(wn_2) * (-damping + sqrt(damping^2 - 1));
p_2 = sqrt(wn_2) * (-damping - sqrt(damping^2 - 1));
%% Bode Diagram
figure;
margin(G);
grid on;
title('Bode Diagram');

%% PARAMETER IDENTIFICATION
% MOTOR0
K_A = 1.6960;
tau_A = 0.0456;

% MOTOR1
K_B = 1.6813;
tau_B = 0.0476;

% Calculation of experimental Jeq and Beq 
Beq_A = a/K_A - b;
Jeq_A = tau_A*(b+Beq_A);

Beq_B = a/K_B - b;
Jeq_B = tau_B*(b+Beq_B);

%% DYNAMICAL MODEL (Continuous time)
syms thetaA thetaB real
M = identified_inertia(0, 0);

M_tilde = 1/a * M;

% Back-emf contribution
B_emf = km * Kg * eye(2);

% Total damping
B_eq = diag([Beq_A, Beq_B]);

B_tilde = 1/a * B_eq + B_emf;

% Continuous State Space Model
Z = zeros(2);
I = eye(2);

Ac = [
    Z  I;
    Z -M_tilde \ B_tilde
];

Bc = [
    Z;
    M_tilde \ I
];
