function pantograph_print_summary(res)
%PANTOGRAPH_PRINT_SUMMARY Print compact run metrics.

cfg = res.cfg;
traj = res.traj;
sim = res.sim;
met = res.met;
mpc = sim.mpcConfigUsed;

fprintf('\n===== Integrated Path + IK + Joint CL Summary =====\n');
fprintf('Path type                    : %s\n', cfg.path.type);
fprintf('Timing law                   : %s\n', cfg.timing.type);
if isfield(cfg, 'startMode') && isfield(cfg.startMode, 'type')
    fprintf('Start mode                   : %s\n', cfg.startMode.type);
end
if isfield(traj, 'hasHomeLeadin') && traj.hasHomeLeadin
    fprintf('Home lead-in                 : %.3f s, %d samples, path starts at k=%d\n', ...
        traj.leadinTime, traj.leadinSamples, traj.pathStartIndex);
end
fprintf('Simulation initial condition : %s\n', cfg.simInit.type);
fprintf('Controller                   : %s\n', cfg.ctrl.type);
fprintf('Feedforward enabled          : %d  (vel=%d, acc=%d, gain=%.2f)\n', cfg.ff.enabled, cfg.ff.useVelocity, cfg.ff.useAcceleration, cfg.ff.gain);
fprintf('Derivative method            : %s\n', cfg.deriv.method);
fprintf('Plant friction/deadzone      : %d\n', cfg.plantNL.enabled);
fprintf('Friction compensation        : %d\n', cfg.fricComp.enabled);
fprintf('Valid samples                : %d\n', traj.N);
if isfield(traj, 'timingInfo') && isfield(traj.timingInfo, 'minSpeedShape')
    fprintf('Timing speed-shape min/max   : %.3f / %.3f\n', traj.timingInfo.minSpeedShape, traj.timingInfo.maxSpeedShape);
end
fprintf('qHome                        : [%.3f %.3f] deg\n', cfg.qHome_deg(1), cfg.qHome_deg(2));
fprintf('Home mode [sL sR]            : [%g %g]\n', traj.modeHome.sL, traj.modeHome.sR);
fprintf('Max FK(IK) reconstruction err: %.3e m\n', max(met.cartReconErr));
fprintf('Min abs(detJ) along path     : %.3e\n', min(abs(traj.detJ)));
fprintf('Max |qdot_des| A/B           : %.3f / %.3f rad/s\n', max(abs(traj.qDotDes(:,1))), max(abs(traj.qDotDes(:,2))));
fprintf('Max |qddot_des| A/B          : %.3f / %.3f rad/s^2\n', max(abs(traj.qDdotDes(:,1))), max(abs(traj.qDdotDes(:,2))));
fprintf('Max |joint error| A/B        : %.3e / %.3e rad = %.3e / %.3e deg\n', ...
    max(abs(met.jointErr(:,1))), max(abs(met.jointErr(:,2))), rad2deg(max(abs(met.jointErr(:,1)))), rad2deg(max(abs(met.jointErr(:,2)))));
fprintf('Max Cartesian vector error   : %.3e m = %.3f mm\n', max(met.cartErrNorm), 1e3*max(met.cartErrNorm));
fprintf('RMS Cartesian vector error   : %.3e m = %.3f mm\n', rms_local_print(met.cartErrNorm), 1e3*rms_local_print(met.cartErrNorm));
fprintf('Max |normal/cross-track err| : %.3e m = %.3f mm\n', max(abs(met.eNormal)), 1e3*max(abs(met.eNormal)));
fprintf('RMS normal/cross-track err   : %.3e m = %.3f mm\n', rms_local_print(met.eNormal), 1e3*rms_local_print(met.eNormal));
fprintf('Max |tangential/timing err|  : %.3e m = %.3f mm\n', max(abs(met.eTangential)), 1e3*max(abs(met.eTangential)));
fprintf('RMS tangential/timing err    : %.3e m = %.3f mm\n', rms_local_print(met.eTangential), 1e3*rms_local_print(met.eTangential));
fprintf('Max local point-path err     : %.3e m = %.3f mm\n', max(met.contourErrLocal), 1e3*max(met.contourErrLocal));
fprintf('Max global point-path err    : %.3e m = %.3f mm  (diagnostic only)\n', max(met.contourErrGlobal), 1e3*max(met.contourErrGlobal));
fprintf('Max |V| A/B                  : %.3f / %.3f V\n', max(abs(sim.V(:,1))), max(abs(sim.V(:,2))));
fprintf('Saturation fraction A/B      : %.2f / %.2f %%\n', 100*mean(sim.sat(:,1)), 100*mean(sim.sat(:,2)));
fprintf('Max |dV| per fast sample A/B : %.3f / %.3f V/sample\n', met.actDiag.maxAbsDV_sample(1), met.actDiag.maxAbsDV_sample(2));
fprintf('dV-limit hit fraction A/B    : %.2f / %.2f %%\n', 100*met.actDiag.dVHitFrac(1), 100*met.actDiag.dVHitFrac(2));
fprintf('Max IK reference jump        : %.3f deg at t=%.4f s\n', rad2deg(met.jumpDiag.maxNormJump), met.jumpDiag.maxJumpTime);
fprintf('Median IK reference jump     : %.3f deg/sample\n', rad2deg(met.jumpDiag.medianNormJump));
fprintf('Max joint-step / median      : %.1f x\n', met.jumpDiag.maxToMedianRatio);
fprintf('Desired path min sigma(J)    : %.3e\n', min(met.jacDes.sigmaMin,[],'omitnan'));
fprintf('Desired path max cond(J)     : %.3e\n', max(met.jacDes.condJ,[],'omitnan'));
fprintf('Desired path max |cos cols|  : %.4f\n', max(abs(met.jacDes.cosCols),[],'omitnan'));

if isfield(sim,'mpcSolveTime')
    solveIdx = sim.mpcDidSolve & ~isnan(sim.mpcExitflag);
    good = sim.mpcExitflag(solveIdx) > 0;
    st = sim.mpcSolveTime(solveIdx);
    fprintf('MPC prediction K A/B         : %.3f / %.3f rad/s/V\n', sim.motorMPC.Kvec(1), sim.motorMPC.Kvec(2));
    fprintf('MPC prediction tau A/B       : %.3f / %.3f s\n', sim.motorMPC.tauVec(1), sim.motorMPC.tauVec(2));
    if isfield(mpc,'useJacobianCost') && mpc.useJacobianCost
        fprintf('MPC Jacobian-shaped cost     : on (%s)\n', mpc.jacobianCostMode);
        if strcmpi(mpc.jacobianCostMode,'tangent_normal') || strcmpi(mpc.jacobianCostMode,'tangential_normal')
            fprintf('MPC task weights wt/wn       : %.3e / %.3e\n', mpc.wTaskTangential, mpc.wTaskNormal);
        else
            fprintf('MPC task weight isotropic    : %.3e\n', mpc.wTaskIso);
        end
    else
        fprintf('MPC Jacobian-shaped cost     : off\n');
    end
    fprintf('Real plant K A/B             : %.3f / %.3f rad/s/V\n', sim.motorReal.Kvec(1), sim.motorReal.Kvec(2));
    fprintf('Real plant tau A/B           : %.3f / %.3f s\n', sim.motorReal.tauVec(1), sim.motorReal.tauVec(2));
    fprintf('MPC updates / fast samples   : %d / %d = %.2f %%\n', nnz(solveIdx), numel(sim.mpcExitflag), 100*nnz(solveIdx)/numel(sim.mpcExitflag));
    fprintf('MPC QP good exit at updates  : %.2f %%\n', 100*mean(good,'omitnan'));
    fprintf('MPC QP solve mean/p99/max    : %.3f / %.3f / %.3f ms\n', ...
        1e3*mean(st,'omitnan'), 1e3*prctile(st,99), 1e3*max(st));
    fprintf('MPC RT target mean/p99/max   : %.3f / %.3f / %.3f ms; hard Ts %.3f ms\n', ...
        mpc.rtTargetMean_ms, mpc.rtTargetP99_ms, mpc.rtTargetMax_ms, mpc.rtHardLimit_ms);
elseif isfield(sim,'motorCtrl')
    fprintf('Controller/observer nominal K A/B  : %.3f / %.3f rad/s/V\n', sim.motorCtrl.Kvec(1), sim.motorCtrl.Kvec(2));
    fprintf('Controller/observer nominal tau A/B: %.3f / %.3f s\n', sim.motorCtrl.tauVec(1), sim.motorCtrl.tauVec(2));
    fprintf('Real plant K A/B                   : %.3f / %.3f rad/s/V\n', sim.motorReal.Kvec(1), sim.motorReal.Kvec(2));
    fprintf('Real plant tau A/B                 : %.3f / %.3f s\n', sim.motorReal.tauVec(1), sim.motorReal.tauVec(2));
end
if isfield(sim,'stuck')
    fprintf('Stiction fraction A/B        : %.2f / %.2f %%\n', 100*mean(sim.stuck(:,1)), 100*mean(sim.stuck(:,2)));
end
fprintf('Selected IK classes present  : %s\n', mat2str(unique(traj.selClass).'));
fprintf('Mode signs [sL sR] present   :\n'); disp(unique(traj.modeSigns, 'rows'));
fprintf('===================================================\n\n');
end

