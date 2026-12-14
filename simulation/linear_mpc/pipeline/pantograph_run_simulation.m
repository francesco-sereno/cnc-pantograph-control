function res = pantograph_run_simulation(cfg)
%PANTOGRAPH_RUN_SIMULATION Full pipeline: trajectory -> controller simulation -> metrics.

traj = pantograph_generate_trajectory(cfg);
sim = pantograph_simulate_controller(cfg, traj);
met = pantograph_compute_metrics(cfg, traj, sim);

res = struct();
res.cfg = cfg;
res.traj = traj;
res.sim = sim;
res.met = met;
end
