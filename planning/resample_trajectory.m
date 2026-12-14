function smooth_waypoints = resample_trajectory(waypoints, T_total, Ts)
    % RESAMPLE_TRAJECTORY evenly spaces points along a path to ensure constant velocity.
    % waypoints: [N x 2] raw Cartesian coordinates from G-code
    % T_total: Desired time in seconds to complete the drawing
    % Ts: Sample time of the MPC (e.g., 0.002)

    % Calculate total number of simulation steps required
    num_steps = round(T_total / Ts);
    N = size(waypoints, 1);
    
    % 1. Calculate cumulative physical distance along the raw path
    cumulative_dist = zeros(N, 1);
    for i = 2:N
        % Euclidean distance between consecutive points
        segment_dist = norm(waypoints(i,:) - waypoints(i-1,:));
        cumulative_dist(i) = cumulative_dist(i-1) + segment_dist;
    end
    
    % 2. Normalize the distance to create a progression array from 0 to 1
    progression_raw = cumulative_dist / cumulative_dist(end);
    
    % 3. Clean up duplicate points
    % If the G-code has two identical lines, it crashes the interpolator.
    % 'unique' removes duplicates and ensures the progression strictly increases.
    [progression_unique, unique_idx] = unique(progression_raw, 'stable');
    waypoints_unique = waypoints(unique_idx, :);
    
    % 4. Create a perfectly uniform time progression
    progression_smooth = linspace(0, 1, num_steps)';
    
    % 5. Interpolate X and Y over the smooth progression
    X_smooth = interp1(progression_unique, waypoints_unique(:,1), progression_smooth, 'linear');
    Y_smooth = interp1(progression_unique, waypoints_unique(:,2), progression_smooth, 'linear');
    
    smooth_waypoints = [X_smooth, Y_smooth];
    
    fprintf('Resampled %d raw G-code points into %d smooth trajectory steps.\n', N, num_steps);
end