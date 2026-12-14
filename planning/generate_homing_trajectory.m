function homing_traj = generate_homing_trajectory(current_pos, target_pos, T_home, Ts)
    % Generates a smooth, 5th-order minimum-jerk trajectory.
    % current_pos: [X, Y] where the robot is currently resting
    % target_pos:  [X, Y] the first point of the G-code drawing
    % T_home:      Time in seconds to complete the move (e.g., 2.0)
    % Ts:          Sample time (e.g., 0.002)

    % Generate time vector
    t = (0:Ts:T_home)';
    
    % Normalized time (goes from 0 to 1)
    tau = t / T_home;
    
    % 5th Order Minimum Jerk Polynomial Equation
    % s(t) maps time to a smooth S-curve from 0 to 1
    s = 10*(tau.^3) - 15*(tau.^4) + 6*(tau.^5);
    
    % Interpolate X and Y smoothly
    X = current_pos(1) + (target_pos(1) - current_pos(1)) * s;
    Y = current_pos(2) + (target_pos(2) - current_pos(2)) * s;
    
    homing_traj = [X, Y];
end