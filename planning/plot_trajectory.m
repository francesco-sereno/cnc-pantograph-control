% Plot Desired trajectory vs Obtained trajectory

figure; hold on; grid on; axis equal;
plot(XY_Target(:,1), XY_Target(:,2), 'w', 'LineWidth', 1.5, 'DisplayName', 'Target');
plot(XY_Actual(:,1), XY_Actual(:,2), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Actual MPC');
legend; title('MPC Tracking Performance');

%%
[rmse, max_err, err_over_time] = calculate_trajectory_error(XY_Actual, XY_Target);

%% =========================================================================
% RIGID 5-BAR LINKAGE MPC ANIMATOR (CENTIMETERS)
% ==========================        ===============================================
disp('Initializing Rigid Robot Animator...');

% --- 1. DATA SANITIZATION (The Fix for Random Motion) ---
% Extract from timeseries if Simulink wrapped it
if isa(Q_Actual, 'timeseries'); Q_Actual = Q_Actual.Data; end
if isa(XY_Target, 'timeseries'); XY_Target = XY_Target.Data; end

% CRUSH 3D arrays into 2D arrays (Fixes the [1 x 2 x N] Simulink bug)
Q_Actual = squeeze(Q_Actual);
XY_Target = squeeze(XY_Target);

% Force Q_Actual to be exactly [N rows x 2 columns]
if size(Q_Actual, 1) == 2 && size(Q_Actual, 2) > 2
    Q_Actual = Q_Actual';
elseif size(Q_Actual, 2) == 3 % If Simulink accidentally logged [Time, thA, thB]
    Q_Actual = Q_Actual(:, 2:3);
end

% Force XY_Target to be exactly [N rows x 2 columns]
if size(XY_Target, 1) == 2 && size(XY_Target, 2) > 2
    XY_Target = XY_Target';
elseif size(XY_Target, 2) == 3
    XY_Target = XY_Target(:, 2:3);
end

% --- 2. Robot Physical Parameters (IN CM) ---
Lb = 12.7; 
Bx = 25.4; 
assemblyUpper = 1;
Base_A = [0, 0];
Base_B = [Bx, 0];

N_total = size(Q_Actual, 1);
speed_multiplier = 5; % Skips frames for real-time playback

% --- 3. Pre-calculate the Exact End-Effector Trace ---
E_trace_x = zeros(N_total, 1);
E_trace_y = zeros(N_total, 1);

for k = 1:N_total
    [Ex, Ey, ~] = pantograph_fk_numeric(Q_Actual(k,1), Q_Actual(k,2), Lb, Bx, assemblyUpper);
    E_trace_x(k) = Ex;
    E_trace_y(k) = Ey;
end

% --- 4. Animation Setup ---
fig = figure('Name', 'MPC Robot Simulator', 'Color', 'w', 'Position', [100, 100, 800, 600]);
hold on; grid on; axis equal;

% Set limits in CM
xlim([-5, 30]);
ylim([-5, 25]);
xlabel('X [cm]'); ylabel('Y [cm]');
title('Rigid MPC Trajectory Tracking');

% Target Path
plot(XY_Target(:,1), XY_Target(:,2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Target Path');

% Dynamic objects
actual_trace = plot(NaN, NaN, 'r-', 'LineWidth', 2, 'DisplayName', 'Actual Path');
arm_left     = plot(NaN, NaN, '-', 'Color', 'b', 'LineWidth', 3, 'DisplayName', 'Left Arm');
arm_right    = plot(NaN, NaN, '-', 'Color', '#0072BD', 'LineWidth', 3, 'DisplayName', 'Right Arm');
joints       = plot(NaN, NaN, 'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'y', 'HandleVisibility', 'off');

legend('Location', 'northeast');

% --- 5. Animation Loop ---
disp('Playing Simulation...');
for i = 1 : speed_multiplier : N_total
    
    thA = Q_Actual(i, 1);
    thB = Q_Actual(i, 2);
    
    % Calculate elbows in CM
    C = [Lb * cos(thA), Lb * sin(thA)];
    D = [Bx - Lb * sin(thB), Lb * cos(thB)];
    
    Ex = E_trace_x(i);
    Ey = E_trace_y(i);
    
    % Update visual traces
    set(actual_trace, 'XData', E_trace_x(1:i), 'YData', E_trace_y(1:i));
    set(arm_left, 'XData', [Base_A(1), C(1), Ex], 'YData', [Base_A(2), C(2), Ey]);
    set(arm_right, 'XData', [Base_B(1), D(1), Ex], 'YData', [Base_B(2), D(2), Ey]);
    set(joints, 'XData', [Base_A(1), Base_B(1), C(1), D(1), Ex], ...
                'YData', [Base_A(2), Base_B(2), C(2), D(2), Ey]);
    
    drawnow;
    if ~ishandle(fig); break; end
end
disp('Simulation Playback Complete!');

% =========================================================================
% LOCAL FUNCTION: YOUR EXACT FORWARD KINEMATICS
% =========================================================================
function [Ex_fk, Ey_fk, fkValid] = pantograph_fk_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper)
    A = [0; 0];
    B = [Bx; 0];
    C = [Lb*cos(thetaA); Lb*sin(thetaA)];
    D = [Bx - Lb*sin(thetaB); Lb*cos(thetaB)];
    dx = D(1) - C(1);
    dy = D(2) - C(2);
    d = sqrt(dx*dx + dy*dy);
    if d > 2*Lb || d < 1e-12
        fkValid = false;
        Ex_fk = 0;
        Ey_fk = 0;
        return;
    end
    mx = 0.5*(C(1) + D(1));
    my = 0.5*(C(2) + D(2));
    h2 = Lb*Lb - (0.5*d)*(0.5*d);
    if h2 < 0; h2 = 0; end
    h = sqrt(h2);
    nx = -dy/d;
    ny = dx/d;
    Ex1 = mx + h*nx;
    Ey1 = my + h*ny;
    Ex2 = mx - h*nx;
    Ey2 = my - h*ny;
    fkValid = true;
    if assemblyUpper == 1
        if Ey1 >= Ey2
            Ex_fk = Ex1;
            Ey_fk = Ey1;
        else
            Ex_fk = Ex2;
            Ey_fk = Ey2;
        end
    else
        if Ey1 < Ey2
            Ex_fk = Ex1;
            Ey_fk = Ey1;
        else
            Ex_fk = Ex2;
            Ey_fk = Ey2;
        end
    end
end

%% =========================================================================
% COMPUTATIONAL LOAD (ITERATIONS NEEDED)
% =========================================================================

% Extract the integer array
if isa(MPC_Iterations, 'timeseries')
    iters = squeeze(MPC_Iterations.Data); 
else
    iters = squeeze(MPC_Iterations); 
end

% Create time vector
Ts = 0.002;
t = (0:length(iters)-1) * Ts;

% Plot
figure('Name', 'QP Solver Iterations', 'Color', 'w');
plot(t, iters, 'r-', 'LineWidth', 1.5);
grid on;
title('MPC Computational Load (QP Iterations)');
xlabel('Simulation Time [s]');
ylabel('Iterations per Step');
ylim([0, max(iters) + 2]);