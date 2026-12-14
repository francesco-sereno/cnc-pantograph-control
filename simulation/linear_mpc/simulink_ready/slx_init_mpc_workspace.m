function slx = slx_init_mpc_workspace(cfg)
%SLX_INIT_MPC_WORKSPACE Build base-workspace variables for the Simulink MPC blocks.
%
% Usage:
%   cfg = pantograph_default_config;
%   cfg.mpc.useMoveBlocking = true;
%   cfg.mpc.blockPattern = 5*ones(1,10);
%   slx = slx_init_mpc_workspace(cfg);
%
% Then use the fields of slx in Constant blocks / MATLAB Function block inputs.

if ~isfield(cfg.mpc,'useMoveBlocking') || ~cfg.mpc.useMoveBlocking
    warning('For the Simulink-ready design, enabling move-blocked 50x10 MPC.');
    cfg.mpc.useMoveBlocking = true;
    cfg.mpc.TsPred = cfg.Ts;
    cfg.mpc.blockPattern = 5*ones(1,10);
end

ref = slx_prepare_reference_tables(cfg);

slx = struct();
slx.cfg = cfg;
slx.ref = ref;

% Simulation/hardware initial-condition bookkeeping.
% - path_start: desktop comparison starts at the first IK reference sample.
% - home      : desktop comparison starts at cfg.qHome, matching a lab workflow
%               where the robot is physically homed before enabling control.
switch lower(cfg.simInit.type)
    case 'path_start'
        qSim0 = ref.q(1,:);
    case 'home'
        qSim0 = cfg.qHome;
    otherwise
        error('Unknown cfg.simInit.type: %s', cfg.simInit.type);
end
slx.qSim0 = qSim0(:).';
slx.qA0 = slx.qSim0(1);
slx.qB0 = slx.qSim0(2);
slx.wA0 = 0;
slx.wB0 = 0;
slx.x0 = [slx.qA0; slx.wA0; slx.qB0; slx.wB0];
slx.xhat0 = slx.x0;
slx.xhatMpc0 = slx.x0;
try
    slx.E0 = pantograph_fk_branch(slx.qA0, slx.qB0, cfg.prm.Lb, cfg.prm.Bx, cfg.prm.assemblyChoice);
    slx.E0 = slx.E0(:).';
catch ME
    warning('Could not compute slx.E0: %s', ME.message);
    slx.E0 = [NaN NaN];
end

% Fixed-size reference tables for Constant blocks.
slx.qTable  = ref.q;
slx.qdTable = ref.qd;
slx.ETable  = ref.E;
slx.TTable  = ref.T;
slx.NTable  = ref.N;
slx.TsTable = ref.Ts;

% Geometry/model constants.
slx.Lb = cfg.prm.Lb;
slx.Bx = cfg.prm.Bx;
slx.assemblyUpper = double(strcmpi(cfg.prm.assemblyChoice,'upper'));
slx.Kvec = cfg.motorMPC.Kvec(:);
slx.tauVec = cfg.motorMPC.tauVec(:);

% Desktop Simulink plant parameters. These are the simulated real plant,
% separate from the nominal MPC/observer model above.
[slx.KplantA, slx.tauPlantA] = motor_joint_params(cfg.motorReal, 1);
[slx.KplantB, slx.tauPlantB] = motor_joint_params(cfg.motorReal, 2);

% Constraints.
slx.qMin  = deg2rad([-80; -80]);
slx.qMax  = deg2rad([ 80;  80]);
if isfield(cfg.mpc,'qMin'), slx.qMin = cfg.mpc.qMin(:); end
if isfield(cfg.mpc,'qMax'), slx.qMax = cfg.mpc.qMax(:); end
slx.qdMin = cfg.mpc.qdMin(:);
slx.qdMax = cfg.mpc.qdMax(:);
slx.Vmin  = cfg.mpc.Vmin(:);
slx.Vmax  = cfg.mpc.Vmax(:);
slx.dVmin = cfg.mpc.dVmin(:);
slx.dVmax = cfg.mpc.dVmax(:);

% Costs as diagonal vectors for fixed-size MATLAB Function inputs.
slx.QqDiag  = diag(cfg.mpc.Qq);
slx.QvDiag  = diag(cfg.mpc.Qv);
slx.RuDiag  = diag(cfg.mpc.Ru);
slx.RduDiag = diag(cfg.mpc.Rdu);
slx.wTangential = cfg.mpc.wTaskTangential;
slx.wNormal     = cfg.mpc.wTaskNormal;
slx.useJacobianCost = double(cfg.mpc.useJacobianCost);
slx.useJointBox     = double(cfg.mpc.useJointBox);
slx.useVelocityBox  = double(cfg.mpc.useVelocityBox);

% Logging/sample settings.
slx.TsFast = cfg.Ts;
slx.TsPred = cfg.mpc.TsPred;
slx.blockPattern = cfg.mpc.blockPattern(:).';
slx.NpFull = sum(slx.blockPattern);
slx.Nc = numel(slx.blockPattern);
slx.MPCUpdatePeriod = slx.blockPattern(1)*slx.TsPred;

assignin('base','slx',slx);
assignin('base','qTable',slx.qTable);
assignin('base','qdTable',slx.qdTable);
assignin('base','ETable',slx.ETable);
assignin('base','TTable',slx.TTable);
assignin('base','NTable',slx.NTable);
assignin('base','TsTable',slx.TsTable);
assignin('base','qSim0',slx.qSim0);
assignin('base','qA0',slx.qA0);
assignin('base','qB0',slx.qB0);
assignin('base','wA0',slx.wA0);
assignin('base','wB0',slx.wB0);
assignin('base','x0',slx.x0);
assignin('base','xhat0',slx.xhat0);
assignin('base','xhatMpc0',slx.xhatMpc0);

fprintf('\nSimulink MPC workspace initialized.\n');
fprintf('  NpFull=%d, Nc=%d, blockPattern=[%s]\n', slx.NpFull, slx.Nc, num2str(slx.blockPattern));
fprintf('  prediction Ts=%.4f s, MPC update period=%.4f s\n', slx.TsPred, slx.MPCUpdatePeriod);
fprintf('  simInit=%s, qSim0=[%.6f %.6f] rad, E0=[%.4f %.4f] m\n', ...
    cfg.simInit.type, slx.qA0, slx.qB0, slx.E0(1), slx.E0(2));
fprintf('  plant TF params: A K=%.6g tau=%.6g, B K=%.6g tau=%.6g\n', ...
    slx.KplantA, slx.tauPlantA, slx.KplantB, slx.tauPlantB);
fprintf('  Put slx.<field> constants into the MATLAB Function block inputs.\n\n');
end
