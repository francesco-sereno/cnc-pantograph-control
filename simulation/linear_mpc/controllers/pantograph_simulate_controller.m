function sim = pantograph_simulate_controller(cfg, traj)
%PANTOGRAPH_SIMULATE_CONTROLLER Dispatches MPC or non-MPC closed-loop simulation.

switch lower(cfg.simInit.type)
    case 'path_start'
        qSim0 = traj.qDes(1,:);
    case 'home'
        qSim0 = cfg.qHome;
    otherwise
        error('Unknown simInit.type: %s', cfg.simInit.type);
end

mpc = cfg.mpc;
mpc.enabled = strcmpi(cfg.ctrl.type,'mpc');

if strcmpi(cfg.ctrl.type,'mpc')
    sim = simulate_two_joint_linear_mpc(traj.t, traj.qDes, traj.qDotDes, qSim0, cfg.motorReal, cfg.motorMPC, mpc, cfg.Ts, traj.Edes, cfg.prm, cfg.plantNL, cfg.estimator);
else
    sim = simulate_two_joint_closed_loop(traj.t, traj.qDes, traj.qDotDes, traj.qDdotDes, qSim0, cfg.motorReal, cfg.motorCtrl, cfg.ctrl, cfg.estimator, cfg.ff, cfg.plantNL, cfg.fricComp, cfg.Ts);
end

sim.qSim0 = qSim0;
sim.mpcConfigUsed = mpc;
end

