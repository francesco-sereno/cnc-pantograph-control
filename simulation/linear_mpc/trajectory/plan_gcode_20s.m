assert(exist('gcodeFile','var') && isfile(gcodeFile), ...
    'Set gcodeFile to the path of a local G-code file before running this script.');
% 1. Parse the G-code directly into raw X/Y coordinates
% (This scales it to the 10x10cm workspace)
raw_trajectory = parse_gcode_to_workspace(gcodeFile);

% 2. ====== RESAMPLE THE TRAJECTORY (The Magic Fix) ======
Ts = 0.002;
T_draw = 20;
sharp_angle_threshold = 40; % Adjust this to control how sensitive it is to corners

smooth_trajectory = resample_with_exact_stops(raw_trajectory, T_draw, Ts, sharp_angle_threshold);
% 3. ====== THE NEW HOMING PHASE ======
start_point = smooth_trajectory(1, :);

% Define where the robot physically is when you turn on the power
% (Assuming meters here. Change to [12.7, 12.7] if using cm)
robot_resting_pos = [0.127, 0.127]; 

T_home = 2.0; % Take 2 seconds to smoothly move to the start line

homing_phase = generate_homing_trajectory(robot_resting_pos, start_point, T_home, Ts);

% Combine them (Homing Phase + Drawing Phase)
safe_trajectory = [homing_phase; smooth_trajectory];

% 4. Process it through your robot's Inverse Kinematics
[Q_array, safe] = process_trajectory_to_joint_space(safe_trajectory);

if safe
    disp('Joint reference Q_array generated.');
end
