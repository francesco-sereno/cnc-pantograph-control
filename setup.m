function root = setup()
%SETUP Add project code only. No models, data or controller scripts are loaded.
root = fileparts(mfilename('fullpath'));
folders = {'analysis','identification','modeling','planning','adaptive_mpc', ...
    'joint_control','joint_control/lqg','joint_control/lqi'};
for k = 1:numel(folders)
    addpath(fullfile(root,folders{k}));
end
addpath(genpath(fullfile(root,'simulation','linear_mpc')));
end
