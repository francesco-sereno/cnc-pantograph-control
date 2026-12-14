function res = run_pantograph_modular()
%RUN_PANTOGRAPH_MODULAR Main entry point for the modular pantograph simulation.
% The entry point adds the local simulation and shared planning functions,
% builds the default config, runs trajectory generation + controller simulation,
% prints the summary, and creates plots/animation.

rootDir = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(fileparts(rootDir)), 'planning'));
addpath(genpath(rootDir));

cfg = pantograph_default_config();
res = pantograph_run_simulation(cfg);
pantograph_print_summary(res);
pantograph_plot_results(res);
end
