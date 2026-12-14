linearDir = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(fileparts(linearDir)), 'planning'));
addpath(genpath(linearDir));

% G-code exact trajectory version of the Simulink workspace initializer.
% This keeps traj_tracking_MPC_LAB.slx unchanged and only changes the offline
% reference table generation path.
cfg = pantograph_default_config();
cfg.path.type = 'gcode_exact';

assert(exist('gcodeFile','var') && isfile(gcodeFile), ...
    'Set gcodeFile to an existing local G-code file.');
cfg.path.gcode.filename = gcodeFile;

KALMAN_CONFIG;
cfg.estimator.Ld = Ld;
if exist('Ld1','var')
    cfg.estimator.Ld1 = Ld1;
else
    cfg.estimator.Ld1 = Ld;
end

slx = slx_init_mpc_workspace(cfg);
