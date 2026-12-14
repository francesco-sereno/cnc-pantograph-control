% 1. Generate the raw trajectory (Cartesian X, Y)
raw_trajectory = generate_complex_trajectory(5, 3, 5, 2000);
%raw_trajectory = generate_AM_logo_trajectory(2500);

% Add a 2-second homing delay to the start of the trajectory
start_point = raw_trajectory(1, :);
homing_phase = repmat(start_point, 1000, 1);

% Combine them
safe_trajectory = [homing_phase; raw_trajectory];

% 2. Process it through your robot's specific kinematics
[Q_array, safe] = process_trajectory_to_joint_space(safe_trajectory);

% 3. Send it to Simulink's memory
if safe
    % The 'MPC_Reference_Slicer' block in Simulink will automatically 
    % look for a variable named 'Q_target_array' in the workspace.
    Q_target_array = Q_array; 
    disp('Joint reference generated.');
end

% Force the starting position to be a strict [2x1] column vector
q_init = [Q_target_array(1, 1); Q_target_array(1, 2)];
