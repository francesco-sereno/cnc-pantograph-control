%% Plant parameters
Kplant = 1.69;      % identified gain
tau    = 0.046;     % identified time constant [s]
%% Desired specs
ts_des = 0.20;      % desired settling time [s], 2% criterion
PO_des = 5;         % desired percent overshoot
%% Continuous-time state-space model
A = [0 1;
    0 -1/tau];
B = [0;
    Kplant/tau];
C = [1 0];
D = 0;
%% Step 1: compute damping ratio zeta from overshoot
zeta = -log(PO_des/100) / sqrt(pi^2 + (log(PO_des/100))^2);
%% Step 2: compute natural frequency wn from settling time
wn = 4/(zeta*ts_des);   % 2% settling-time approximation
%% Step 3: desired poles
p1 = -zeta*wn + 1j*wn*sqrt(1-zeta^2);
p2 = -zeta*wn - 1j*wn*sqrt(1-zeta^2);
p_des = [p1 p2];
%% Step 4: compute gains analytically
k1 = (tau/Kplant)*wn^2;
k2 = (tau/Kplant)*(2*zeta*wn) - 1/Kplant;
Kx = [k1 k2];
%% Step 5: reference scaling
% General formula
Nbar = -1/(C*((A - B*Kx)\B));
% For this specific plant it should match k1 numerically
Nbar_simple = k1;
