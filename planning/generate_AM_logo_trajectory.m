function waypoints = generate_AM_logo_trajectory(num_points)
    % Generates a raw [N x 2] array of waypoints for the AM trajectory.
    if nargin < 1
        num_points = 2500; % High resolution for smooth tracking
    end

    % ====== PARAMETERS ======
    x_start   = 0.10;
    x_end     = 0.18;
    y_center  = 0.127;
    amplitude = 0.025;

    % ====== TRAJECTORY MATH ======
    % Create a linear progression vector from 0 to 1
    tau = linspace(0, 1, num_points)';
    theta = tau * 2 * pi;

    % Calculate X and Y
    X = x_start + tau * (x_end - x_start);
    Y = y_center + amplitude * sin(theta) .* sin(18 * theta);

    % ====== OUTPUT MATRIX ======
    waypoints = [X, Y];
    
    % Optional: Plot it so you can verify the shape
    figure;
    plot(X, Y, 'k', 'LineWidth', 1.5);
    title('AM Trajectory Cartesian Waypoints');
    xlabel('X [m]'); ylabel('Y [m]');
    axis equal; grid on;
end