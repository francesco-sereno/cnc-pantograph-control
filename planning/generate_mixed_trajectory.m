function trajectory = generate_mixed_trajectory(start_point, segments, V_avg, Ts)
    % Generates a trajectory of lines and arcs with Exact Stop minimum-jerk physics.
    %
    % Inputs:
    %   start_point: [X, Y] where the drawing begins.
    %   segments:    [N x 5] matrix defining the path.
    %                Row format: [Type, X_end, Y_end, X_center, Y_center]
    %                Type 0 = Line (Center is ignored)
    %                Type 1 = Arc CCW
    %                Type -1 = Arc CW
    %   V_avg:       Average speed (cm/s).
    %   Ts:          Sample time (0.002s).

    trajectory = [];
    P_curr = start_point;

    for i = 1:size(segments, 1)
        type = segments(i, 1);
        P_next = [segments(i, 2), segments(i, 3)];
        
        if type == 0 
            % ====== STRAIGHT LINE ======
            L = norm(P_next - P_curr);
            if L < 1e-4; continue; end
            
            T_seg = L / V_avg;
            N = max(2, round(T_seg / Ts));
            tau = linspace(0, 1, N)';
            s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5; % Stop-and-Go Physics
            
            X = P_curr(1) + (P_next(1) - P_curr(1)) * s;
            Y = P_curr(2) + (P_next(2) - P_curr(2)) * s;
            
        elseif type == 1 || type == -1 
            % ====== CIRCULAR ARC ======
            P_center = [segments(i, 4), segments(i, 5)];
            
            % Calculate Radius (Average start and end to prevent floating point errors)
            R = (norm(P_curr - P_center) + norm(P_next - P_center)) / 2;
            
            % Calculate5 angles
            th_start = atan2(P_curr(2) - P_center(2), P_curr(1) - P_center(1));
            th_end   = atan2(P_next(2) - P_center(2), P_next(1) - P_center(1));
            
            % Determine Sweep Angle based on direction
            d_th = th_end - th_start;
            if type == 1 % Counter-Clockwise
                if d_th <= 0; d_th = d_th + 2*pi; end
            else         % Clockwise
                if d_th >= 0; d_th = d_th - 2*pi; end
            end
            
            % Arc Length
            L = R * abs(d_th);
            if L < 1e-4; continue; end
            
            T_seg = L / V_avg;
            N = max(2, round(T_seg / Ts));
            tau = linspace(0, 1, N)';
            s = 10*tau.^3 - 15*tau.^4 + 6*tau.^5; % Stop-and-Go Physics
            
            % Interpolate Angle
            th = th_start + d_th * s;
            X = P_center(1) + R * cos(th);
            Y = P_center(2) + R * sin(th);
        else
            error('Invalid Segment Type at row %d. Use 0, 1, or -1.', i);
        end
        
        % Append to master trajectory (drop last point to avoid duplicates)
        if i < size(segments, 1)
            trajectory = [trajectory; X(1:end-1), Y(1:end-1)];
        else
            trajectory = [trajectory; X, Y]; % Keep the final point
        end
        
        P_curr = P_next; % Move to the next segment
    end
end