linearDir = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(fileparts(linearDir)), 'planning'));
addpath(genpath(linearDir));

% Single source of truth for path/MPC/plant settings.
cfg = pantograph_default_config();

% Observer/Kalman workspace variables used by the current Simulink observer block.
% This script intentionally keeps your KALMAN_CONFIG tuning values; it only
% exposes Ad/Bd/Cd/Dd/Ld/Ld1 in the workspace.
KALMAN_CONFIG;

% Keep MATLAB MPC observer and Simulink observer gain convention synchronized.
% Your observer block uses predictor form, so Ld here is Ad*Mfilter.
cfg.estimator.Ld = Ld;
if exist('Ld1','var')
    cfg.estimator.Ld1 = Ld1;
else
    cfg.estimator.Ld1 = Ld;
end

% Prepare Simulink reference tables, MPC constants, initial conditions, and
% plant parameter variables from cfg.
slx = slx_init_mpc_workspace(cfg);
