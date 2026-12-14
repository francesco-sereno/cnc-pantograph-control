function report = check_mpc_implementation_consistency(cfg, slx)
%CHECK_MPC_IMPLEMENTATION_CONSISTENCY Print the main MATLAB-vs-Simulink consistency items.
if nargin < 1 || isempty(cfg), cfg = pantograph_default_config(); end
if nargin < 2 || isempty(slx), slx = evalin('base','slx'); end
report = struct();
report.cfgMotorMPC_Kvec = cfg.motorMPC.Kvec(:);
report.slxMPC_Kvec = slx.Kvec(:);
report.cfgMotorReal_K = [motor_joint_params(cfg.motorReal,1); motor_joint_params(cfg.motorReal,2)];
report.slxPlant_Ktau = [slx.KplantA slx.tauPlantA; slx.KplantB slx.tauPlantB];
report.estimatorType = cfg.estimator.type;
if isfield(cfg.estimator,'Ld'), report.cfg_Ld = cfg.estimator.Ld(:); end
if isfield(cfg.estimator,'Ld1'), report.cfg_Ld1 = cfg.estimator.Ld1(:); end

fprintf('\n=== MPC implementation consistency check ===\n');
fprintf('Estimator type: %s\n', cfg.estimator.type);
fprintf('MPC nominal Kvec cfg/slx: [%.6g %.6g] / [%.6g %.6g]\n', ...
    cfg.motorMPC.Kvec(1), cfg.motorMPC.Kvec(2), slx.Kvec(1), slx.Kvec(2));
fprintf('MPC nominal tauVec cfg/slx: [%.6g %.6g] / [%.6g %.6g]\n', ...
    cfg.motorMPC.tauVec(1), cfg.motorMPC.tauVec(2), slx.tauVec(1), slx.tauVec(2));
fprintf('Real/desktop plant A: K=%.6g tau=%.6g\n', slx.KplantA, slx.tauPlantA);
fprintf('Real/desktop plant B: K=%.6g tau=%.6g\n', slx.KplantB, slx.tauPlantB);
if isfield(cfg.estimator,'Ld')
    fprintf('MATLAB observer Ld  = [%.12g; %.12g]\n', cfg.estimator.Ld(1), cfg.estimator.Ld(2));
end
if isfield(cfg.estimator,'Ld1')
    fprintf('MATLAB observer Ld1 = [%.12g; %.12g]\n', cfg.estimator.Ld1(1), cfg.estimator.Ld1(2));
end
fprintf('Reference table length = %d, Ts = %.6g s\n', size(slx.ETable,1), slx.TsTable);
fprintf('simInit=%s, q0=[%.6f %.6f] rad, E0=[%.6f %.6f] m\n', ...
    cfg.simInit.type, slx.qA0, slx.qB0, slx.E0(1), slx.E0(2));
fprintf('============================================\n\n');
end
