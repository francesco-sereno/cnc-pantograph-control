function met = pantograph_compute_metrics(cfg, traj, sim)
%PANTOGRAPH_COMPUTE_METRICS FK, contour errors, jump diagnostics, Jacobian diagnostics.

N = traj.N;
prm = cfg.prm;
qAct = sim.qAct;

Eact = NaN(N,2);
for k = 1:N
    Eact(k,:) = pantograph_fk_branch(qAct(k,1), qAct(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
end

jointErr = traj.qDes - qAct;
cartErrVec = traj.Edes - Eact;
cartErrNorm = vecnorm(cartErrVec, 2, 2);
contourErrGlobal = point_to_polyline_distance(Eact, traj.Edes);
contourErrLocal = local_point_to_path_distance(Eact, traj.Edes, cfg.err.localWindowSamples);
[pathTangent, pathNormal, eTangential, eNormal] = tangential_normal_error(traj.Edes, Eact, cfg.Ts);
contourErr = abs(eNormal);
cartReconErr = vecnorm(traj.EfkDes - traj.Edes, 2, 2);

jumpDiag = reference_jump_diagnostics(traj.t, traj.qDes, traj.Edes);
[jacDes, jacAct] = jacobian_path_diagnostics(traj.qDes, qAct, prm);
actDiag = actuator_diagnostics(sim.V, cfg.motorReal, sim.mpcConfigUsed, cfg.Ts);

met = struct();
met.Eact = Eact;
met.jointErr = jointErr;
met.cartErrVec = cartErrVec;
met.cartErrNorm = cartErrNorm;
met.contourErrGlobal = contourErrGlobal;
met.contourErrLocal = contourErrLocal;
met.pathTangent = pathTangent;
met.pathNormal = pathNormal;
met.eTangential = eTangential;
met.eNormal = eNormal;
met.contourErr = contourErr;
met.cartReconErr = cartReconErr;
met.jumpDiag = jumpDiag;
met.jacDes = jacDes;
met.jacAct = jacAct;
met.actDiag = actDiag;
end

