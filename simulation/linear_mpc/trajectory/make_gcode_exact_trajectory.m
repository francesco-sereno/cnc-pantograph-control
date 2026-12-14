function [Edes, info] = make_gcode_exact_trajectory(cfg)
%MAKE_GCODE_EXACT_TRAJECTORY Exact sampled trajectory from uploaded G-code pipeline.
%
% This function implements the uploaded files as a Simulink-compatible path:
%   parse_gcode_to_workspace -> resample_with_exact_stops ->
%   generate_homing_trajectory -> process_trajectory_to_joint_space.
%
% Returned Edes is Cartesian [N x 2] in meters. The joint-space conversion is
% done later in pantograph_generate_trajectory so the existing SLX receives the
% same qTable/qdTable/ETable interface as before.

if nargin < 1 || isempty(cfg)
    cfg = pantograph_default_config();
end
Ts = cfg.Ts;

% Defaults match trajectory_generator_from_gcode.m exactly.
g = struct();
g.filename = 'logo-tux-svgrepo-com.gcode';
g.T_draw = 20.0;
g.sharp_angle_threshold = 40.0;
g.robot_resting_pos = [0.127, 0.127];
g.T_home = 2.0;
g.workspace_center = [0.127, 0.127];
g.envelope_size = 0.10;
g.doPlot = false;

if isfield(cfg, 'path') && isfield(cfg.path, 'gcode')
    f = fieldnames(cfg.path.gcode);
    for k = 1:numel(f)
        g.(f{k}) = cfg.path.gcode.(f{k});
    end
end

filename = resolve_gcode_filename(g.filename);
raw_trajectory = parse_gcode_to_workspace(filename, ...
    'Center', g.workspace_center, ...
    'EnvelopeSize', g.envelope_size, ...
    'DoPlot', g.doPlot);

smooth_trajectory = resample_with_exact_stops(raw_trajectory, g.T_draw, Ts, g.sharp_angle_threshold);
start_point = smooth_trajectory(1, :);
homing_phase = generate_homing_trajectory(g.robot_resting_pos, start_point, g.T_home, Ts);

% Preserve the uploaded script behavior exactly: concatenate the homing phase
% and drawing phase without deleting the duplicate join point.
Edes = [homing_phase; smooth_trajectory];

info = struct();
info.type = 'gcode_exact';
info.source = 'trajectory_generator_from_gcode.m + parse_gcode_to_workspace.m + resample_with_exact_stops.m + generate_homing_trajectory.m';
info.filename = filename;
info.Ts = Ts;
info.T_draw = g.T_draw;
info.sharp_angle_threshold = g.sharp_angle_threshold;
info.robot_resting_pos = g.robot_resting_pos;
info.T_home = g.T_home;
info.workspace_center = g.workspace_center;
info.envelope_size = g.envelope_size;
info.Nraw = size(raw_trajectory, 1);
info.Ndrawing = size(smooth_trajectory, 1);
info.Nhoming = size(homing_phase, 1);
info.Ntotal = size(Edes, 1);
info.T_total = (info.Ntotal - 1) * Ts;
info.pathStartIndex = info.Nhoming + 1;
info.start_point = start_point;
end

function filename = resolve_gcode_filename(name)
name = char(name);
searchNames = {name};
if ~isfile(name)
    [thisDir,~,~] = fileparts(mfilename('fullpath'));
    searchNames{end+1} = fullfile(thisDir, name);
    searchNames{end+1} = fullfile(fileparts(thisDir), name);
end
for i = 1:numel(searchNames)
    if isfile(searchNames{i})
        filename = searchNames{i};
        return;
    end
end
error(['G-code file not found: %s\n' ...
       'Put the .gcode file in the project root or trajectory folder, or set cfg.path.gcode.filename to its full path.'], name);
end
