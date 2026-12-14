Ts = 0.002;
K  = 1.69;
tau = 0.046;

A = [0 1;
     0 -1/tau];
B = [0;
     K/tau];
C = [1 0];
D = 0;

sysc = ss(A,B,C,D);
sysd = c2d(sysc,Ts,'zoh');

Ad = sysd.A;
Bd = sysd.B;
Cd = sysd.C;
Dd = 0;

p_obs_c = [-80 -100];
p_obs_d = exp(p_obs_c*Ts);

Ld = place(Ad',Cd',p_obs_d).';

PO = 5; ts = 0.2; 
[kp, ki, kv] = compute_piv_gains(K, tau, PO, ts);
ki = 0;

USE_OBSERVER = 0;