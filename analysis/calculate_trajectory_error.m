function [rmse_val, max_error, error_array] = calculate_trajectory_error(XY_actual, XY_target)
    % Calculates the Root Mean Square Error (RMSE) and Maximum Error
    % between an actual and target 2D trajectory.
    %
    % Inputs:
    %   XY_actual: [N x 2] array of actual (X,Y) coordinates
    %   XY_target: [N x 2] array of target (X,Y) coordinates
    %
    % Outputs:
    %   rmse_val: The scalar Root Mean Square Error
    %   max_error: The maximum Euclidean distance error at any single point
    %   error_array: [N x 1] array of Euclidean distances at every step

    % 1. Data Sanitization: Ensure arrays are 2D
    if isa(XY_actual, 'timeseries'); XY_actual = squeeze(XY_actual.Data); end
    if isa(XY_target, 'timeseries'); XY_target = squeeze(XY_target.Data); end
    if size(XY_actual, 1) == 2; XY_actual = XY_actual'; end
    if size(XY_target, 1) == 2; XY_target = XY_target'; end

    % 2. Safety Check: Ensure arrays are the exact same length
    if size(XY_actual, 1) ~= size(XY_target, 1)
        % If they differ (due to simulation stopping early), truncate to the shortest one
        min_len = min(size(XY_actual, 1), size(XY_target, 1));
        XY_actual = XY_actual(1:min_len, :);
        XY_target = XY_target(1:min_len, :);
        warning('Trajectory lengths did not match. Truncated to %d points.', min_len);
    end

    % 3. Calculate Euclidean distance error at every single time step
    % This measures the straight-line distance between the target point and actual point
    error_array = vecnorm(XY_actual - XY_target, 2, 2);

    % 4. Calculate final metrics
    rmse_val = sqrt(mean(error_array.^2));
    max_error = max(error_array);

    % 5. Print out the report
    fprintf('\n--- Trajectory Tracking Metrics ---\n');
    fprintf('RMSE:      %.5f cm\n', rmse_val);
    fprintf('Max Error: %.5f cm\n', max_error);
    fprintf('-----------------------------------\n');
end