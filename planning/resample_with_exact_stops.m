function smooth_trajectory = resample_with_exact_stops(waypoints, T_total, Ts, sharp_angle_deg)
    % Automatically segments a path at sharp corners and applies
    % a stop-and-go (minimum jerk) velocity profile to each segment.
    
    if nargin < 4
        sharp_angle_deg = 45; % Treat any turn sharper than 45 degrees as a full stop
    end

    % 1. Clean up duplicate waypoints
    dist_diff = vecnorm(diff(waypoints), 2, 2);
    valid_idx = [true; dist_diff > 1e-6];
    wp = waypoints(valid_idx, :);
    N = size(wp, 1);
    
    % 2. Identify Sharp Corners
    corner_indices = 1; % Start point is a corner
    for i = 2:(N-1)
        v1 = wp(i,:) - wp(i-1,:);
        v2 = wp(i+1,:) - wp(i,:);
        
        % Calculate angle between vectors
        dot_prod = dot(v1, v2) / (norm(v1) * norm(v2));
        % Clamp for floating point errors
        dot_prod = max(min(dot_prod, 1), -1); 
        angle = acosd(dot_prod);
        
        if angle > sharp_angle_deg
            corner_indices(end+1) = i;
        end
    end
    corner_indices(end+1) = N; % End point is a corner
    
    fprintf('Detected %d distinct segments based on sharp corners.\n', length(corner_indices)-1);
    
    % 3. Calculate total physical distance to allocate time proportionally
    total_distance = sum(vecnorm(diff(wp), 2, 2));
    
    % 4. Build the Stop-and-Go Trajectory
    smooth_trajectory = [];
    
    for k = 1:(length(corner_indices)-1)
        start_idx = corner_indices(k);
        end_idx   = corner_indices(k+1);
        
        segment_wp = wp(start_idx:end_idx, :);
        
        % Calculate distance of this specific segment
        seg_dist = sum(vecnorm(diff(segment_wp), 2, 2));
        
        % Allocate time proportionally based on distance
        seg_time = T_total * (seg_dist / total_distance);
        num_steps = max(2, round(seg_time / Ts));
        
        % Calculate cumulative distance along the segment [0 to 1]
        cum_dist = [0; cumsum(vecnorm(diff(segment_wp), 2, 2))];
        progression_raw = cum_dist / cum_dist(end);
        
        % Ensure strictly monotonic progression for interpolation
        [prog_unique, unique_idx] = unique(progression_raw, 'stable');
        segment_unique = segment_wp(unique_idx, :);
        
        % --- THE MAGIC: Minimum Jerk S-Curve Velocity Profile ---
        tau = linspace(0, 1, num_steps)';
        s_curve = 10*(tau.^3) - 15*(tau.^4) + 6*(tau.^5); 
        
        % Interpolate X and Y using the S-Curve instead of linear time!
        X_smooth = interp1(prog_unique, segment_unique(:,1), s_curve, 'linear');
        Y_smooth = interp1(prog_unique, segment_unique(:,2), s_curve, 'linear');
        
        % Append to full trajectory (drop the last point to avoid duplicates at corners)
        if k < length(corner_indices)-1
            smooth_trajectory = [smooth_trajectory; X_smooth(1:end-1), Y_smooth(1:end-1)];
        else
            smooth_trajectory = [smooth_trajectory; X_smooth, Y_smooth];
        end
    end
end