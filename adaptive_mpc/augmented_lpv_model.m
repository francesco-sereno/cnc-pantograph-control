function model = augmented_lpv_model(x_k)
%#codegen
%
% Returns the exact structure required by
% the Simulink Adaptive MPC block.
%
% INPUT:
%   x_k = [thetaA;
%          thetaB;
%          thetaA_dot;
%          thetaB_dot]
%
% OUTPUT:
%   model structure with fields:
%   A,B,C,D,U,Y,X,DX

%% ============================================================
% PARAMETERS
%% ============================================================

Ts = 0.002;

weakness_factor = 0.8;

% Motor / gearbox
eta_g = 0.9;
Kg     = 70;
km     = 7.68e-3;

% Identified damping
Beq_A = 0.006679899253411;
Beq_B = 0.007341847118931;

% Motor constant
a = 0.128403692307692;

%% ============================================================
% CURRENT OPERATING POINT
%% ============================================================

thetaA = x_k(1);
thetaB = x_k(2);

%% ============================================================
% INERTIA MATRIX
%% ============================================================

M = get_InertiaMatrix(thetaA, thetaB);

% Effective inertia
M_tilde = 1/a * M;

%% ============================================================
% DAMPING MATRIX
%% ============================================================

% Back-emf contribution
B_emf = km * Kg * eye(2);

% Total damping
B_eq = diag([Beq_A, Beq_B]);

B_tilde = 1/a * B_eq + B_emf;

%% ============================================================
% CONTINUOUS STATE-SPACE MODEL
%% ============================================================

Z = zeros(2);
I = eye(2);

Ac = [
    Z  I;
    Z -M_tilde \ B_tilde
];

Bc_real = [
    Z;
    M_tilde \ I
];

Bc_motor = Bc_real * weakness_factor;

% --- THE FIX: 4-Input Architecture ---
% Columns 1 & 2: Motor Voltages (MVs)
% Columns 3 & 4: Physical Friction Disturbances (UDs)
Bc = [Bc_motor, Bc_real];

%% ============================================================
% OUTPUT MODEL
%% ============================================================

% Full-state outputs:
% y = [thetaA thetaB]

Cc = [1, 0, 0, 0; 
         0, 1, 0, 0]; 

Dc = zeros(2,4);

%% ============================================================
% DISCRETIZATION
%% ============================================================

sysc = ss(Ac,Bc,Cc,Dc);

sysd = c2d(sysc, Ts);

%% ============================================================
% BUILD STRUCTURE REQUIRED BY ADAPTIVE MPC
%% ============================================================

model.A = sysd.A;
model.B = sysd.B;
model.C = sysd.C;
model.D = sysd.D;

%% ============================================================
% NOMINAL OPERATING POINTS
%% ============================================================

% Since this is currently implemented as a
% deviation model around the current operating point,
% these are zero.

model.X  = zeros(4,1);
model.DX = zeros(4,1);

model.U  = zeros(4,1);

model.Y  = zeros(2,1);

end
