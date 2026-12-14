function [Edes, info] = make_letter_R_exact_trajectory(cfg)
%MAKE_LETTER_R_EXACT_TRAJECTORY Exact sampled Cartesian trajectory from the
% uploaded trajectory_generator_NEW.m / generate_mixed_trajectory.m files.
%
% Units inside the uploaded generator are cm.  The returned Edes is in m,
% matching the rest of the pantograph project and traj_tracking_MPC_LAB.slx.
%
% The sequence intentionally includes the uploaded Cartesian homing phase:
%   [12.7, 12.7] cm -> [10.0, 7.7] cm
% followed by the exact letter-R line/arc path.  Therefore do not prepend the
% old project joint-space home_leadin on top of this path.

if nargin < 1 || isempty(cfg)
    Ts = 0.002;
else
    Ts = cfg.Ts;
end

V_average = 2.0;          % cm/s, as in trajectory_generator_NEW.m
start_pos = [10.0, 7.7];  % cm

% Row format: [Type, X_end, Y_end, X_center, Y_center]
% Type 0 = line, Type -1 = clockwise arc, Type +1 = counter-clockwise arc.
segments_R = [
     0,  10.0, 17.7,   0.0,  0.0;
     0,  13.0, 17.7,   0.0,  0.0;
    -1,  13.0, 12.7,  13.0, 15.2;
     0,  10.0, 12.7,   0.0,  0.0;
     0,  15.5,  7.7,   0.0,  0.0];

smooth_trajectory_cm = generate_mixed_trajectory(start_pos, segments_R, V_average, Ts);

robot_resting_pos = [12.7, 12.7]; % cm; dead center of workspace
homing_segment = [0, start_pos(1), start_pos(2), 0, 0];
homing_phase_cm = generate_mixed_trajectory(robot_resting_pos, homing_segment, 2.0, Ts);

% Preserve the uploaded script exactly: it concatenates without deleting the
% duplicate join point between the homing phase and the drawing path.
safe_trajectory_cm = [homing_phase_cm; smooth_trajectory_cm];
Edes = safe_trajectory_cm / 100.0;

info = struct();
info.type = 'letter_R_exact';
info.unitsInput = 'cm';
info.unitsOutput = 'm';
info.Ts = Ts;
info.V_average_cm_s = V_average;
info.start_pos_cm = start_pos;
info.robot_resting_pos_cm = robot_resting_pos;
info.segments_R = segments_R;
info.Nhoming = size(homing_phase_cm, 1);
info.Ndrawing = size(smooth_trajectory_cm, 1);
info.Ntotal = size(Edes, 1);
info.T_total = (info.Ntotal - 1) * Ts;
info.pathStartIndex = info.Nhoming + 1;
info.source = 'trajectory_generator_NEW.m + generate_mixed_trajectory.m';
end
