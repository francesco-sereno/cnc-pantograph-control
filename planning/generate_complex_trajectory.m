function waypoints = generate_complex_trajectory(R, r, d, num_points)
    % Generates a complex Spirograph (Hypotrochoid) trajectory.
    % R = Radius of the fixed outer circle
    % r = Radius of the rolling inner circle
    % d = Distance of the pen from the center of the inner circle
    
    if nargin < 4
        % Default parameters that make a cool 5-pointed star/flower
        R = 5; 
        r = 3; 
        d = 5; 
        num_points = 2000;
    end
    
    % 1. Calculate how many full revolutions are needed to close the loop
    revolutions = r / gcd(R, r);
    theta = linspace(0, 2 * pi * revolutions, num_points)';
    
    % 2. The core Parametric Equations
    x_raw = (R - r) * cos(theta) + d * cos(((R - r) / r) * theta);
    y_raw = (R - r) * sin(theta) - d * sin(((R - r) / r) * theta);
    
    % 3. PERFECT CENTERING
    % Find the exact center of the raw mathematical bounding box
    x_center_raw = (max(x_raw) + min(x_raw)) / 2;
    y_center_raw = (max(y_raw) + min(y_raw)) / 2;
    
    % Shift the raw shape so its bounding box is perfectly centered at (0,0)
    x_raw_centered = x_raw - x_center_raw;
    y_raw_centered = y_raw - y_center_raw;
    
    % 4. SCALE TO 10x10cm ENVELOPE
    % Calculate the maximum dimension to ensure it fits the 0.10m box
    max_width = max(x_raw_centered) - min(x_raw_centered);
    max_height = max(y_raw_centered) - min(y_raw_centered);
    max_range = max(max_width, max_height);
    
    % Scale factor to force the maximum dimension to exactly 0.10 meters (10 cm)
    scale_factor = 0.10 / max_range; 
    
    x_scaled = x_raw_centered * scale_factor;
    y_scaled = y_raw_centered * scale_factor;
    
    % 5. SHIFT TO TARGET WORKSPACE
    % Shift to the precise robot center: X=0.127, Y=0.127
    X = x_scaled + 0.127;
    Y = y_scaled + 0.127;
    
    waypoints = [X, Y];
    
    % ====== VISUAL VERIFICATION ======
    figure;
    plot(X, Y, 'b-', 'LineWidth', 1.5);
    hold on;
    
    % Draw the exact 10cm envelope (0.127 ± 0.05)
    env_min = 0.127 - 0.05;
    env_max = 0.127 + 0.05;
    plot([env_min, env_max, env_max, env_min, env_min], ...
         [env_min, env_min, env_max, env_max, env_min], 'r--', 'LineWidth', 1.5);
         
    axis equal; grid on;
    title(sprintf('Centered Trajectory (R=%d, r=%d, d=%d)', R, r, d));
    xlabel('X Workspace (m)'); ylabel('Y Workspace (m)');
    legend('Trajectory', '10cm Envelope (±5cm)', 'Location', 'best');
end