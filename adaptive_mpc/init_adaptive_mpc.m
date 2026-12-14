%% MPC Initialization Script
model = nominal_bus_model(zeros(4,1));

busInfo = Simulink.Bus.createObject(model);
mpc_model_bus = evalin('base', busInfo.busName);

Ts = 0.002;
p = 40;
m = 10;

% 1. Create a "Template" Model
% Adaptive MPC needs a starting point. We use the identified model at 0 position.
% State: [thetaA, thetaB, dot_thetaA, dot_thetaB]
Ac = [zeros(2,2), eye(2,2);
    zeros(2,2), diag([-21.929824561403446, -21.008403361343387])];

Bc = [zeros(2,2);
    diag([37.192982456140250, 35.321428571426637])];

% --- THE FIX: Add Unmeasured Disturbance (UD) Inputs ---
% We duplicate Bc because friction fights the exact same physical channels as the motors
Bc_new = [Bc, Bc];

Cc = [1, 0, 0, 0; 
      0, 1, 0, 0];

Dc = zeros(2,4);

sysc = ss(Ac,Bc_new,Cc,Dc);
sysd = c2d(sysc, Ts);

% --- Tell MATLAB which inputs are which! ---
% 1 and 2 are Manipulated Variables (Motors)
% 3 and 4 are Unmeasured Disturbances (Friction)
sysd = setmpcsignals(sysd, 'MV', [1, 2], 'UD', [3, 4]);

% 2. Define the MPC Object
mpc_obj = mpc(sysd, Ts, p, m);

% Custom estimator selection is commented out in this revision.
%setEstimator(mpc_obj, 'custom');

% 3. Set Horizons (p and m)
mpc_obj.PredictionHorizon = p; % P: Look ahead 80ms
mpc_obj.ControlHorizon = m;    % M: Number of control moves to optimize

% 4. Set Constraints (u_min, u_max)
for i = 1:2
    mpc_obj.MV(i).Min = -10;    % Volts
    mpc_obj.MV(i).Max = 10;     % Volts
    mpc_obj.MV(i).RateMin = -2; % Optional: Limit voltage "jerk"
    mpc_obj.MV(i).RateMax = 2;
end

% 5. Set Weights
% Weights on States (Output Variables)
mpc_obj.Weights.OutputVariables = [1000, 1000];

% Weights on Control Effort (Manipulated Variables)
mpc_obj.Weights.ManipulatedVariables = [0, 0];       % At first I try 0
mpc_obj.Weights.ManipulatedVariablesRate = [0.001, 0.001]; % High = smoother movement

% Force the MPC to aggressively integrate out steady-state errors
setindist(mpc_obj, 'model', tf(400, [1 0]) * eye(2));
