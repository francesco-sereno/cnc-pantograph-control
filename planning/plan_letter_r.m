% --- 1. SETTINGS ---
Ts = 0.002;
V_average = 1.5; % 3.0 cm/s

%%
% --- 2. DEFINE THE SHAPE (The Letter 'R') ---
% Starting at the bottom left of the 'R' stem
start_pos = [10.0, 7.7]; 

% Format: [Type, X_end, Y_end, X_center, Y_center]
% Type 0 = Line, Type -1 = CW Arc
segments_R = [
    % 1. Line UP to the top of the stem
    0,   10.0, 17.7,   0, 0;  
    
    % 2. Line RIGHT to the start of the belly
    0,   13.0, 17.7,   0, 0;  
    
    % 3. CW ARC for the 'belly'. Center is at (13.0, 15.2), Radius is 2.5
    -1,  13.0, 12.7,   13.0, 15.2; 
    
    % 4. Line LEFT back to the middle of the stem
    0,   10.0, 12.7,   0, 0;  
    
    % 5. Diagonal Line DOWN-RIGHT for the right leg
    0,   15.5,  7.7,   0, 0   
];

% --- 3. GENERATE THE TRAJECTORIES ---
smooth_trajectory = generate_mixed_trajectory(start_pos, segments_R, V_average, Ts);

%%
% =========================================================================
% SHAPE 1: THE PEACE SYMBOL
% =========================================================================
% Center: [12.7, 12.7], Radius: 4cm
start_pos = [12.7, 16.7]; % Starting at the absolute top of the circle

segments_peace = [
    % 1. Left semi-circle (CCW) from top to bottom
    1,   12.7,  8.7,   12.7, 12.7;
    
    % 2. Right semi-circle (CCW) from bottom back to top
    1,   12.7, 16.7,   12.7, 12.7;
    
    % 3. Vertical line straight down the middle
    0,   12.7,  8.7,    0, 0;
    
    % 4. Retrace straight up to the center point
    0,   12.7, 12.7,    0, 0;
    
    % 5. Diagonal line down-left (45 degrees)
    0,   9.87,  9.87,   0, 0;
    
    % 6. Retrace back to the center point
    0,   12.7, 12.7,    0, 0;
    
    % 7. Diagonal line down-right (45 degrees)
    0,   15.53, 9.87,   0, 0
];

% --- GENERATE TRAJECTORY ---
smooth_trajectory = generate_mixed_trajectory(start_pos, segments_peace, V_average, Ts);

%%
% =========================================================================
% SHAPE 2: "POLIMI" LOGO TEXT
% =========================================================================
% Text height: 3cm (Y goes from 11.0 to 14.0).
start_pos = [6.0, 11.0]; % Bottom left of the 'P'

segments_polimi = [
    % --- Letter 'P' ---
    0,    6.0, 14.0,   0, 0;       % Stem UP
    0,    7.0, 14.0,   0, 0;       % Top horizontal RIGHT
    -1,   7.0, 12.5,   7.0, 13.25; % CW Semicircle belly DOWN
    0,    6.0, 12.5,   0, 0;       % Horizontal LEFT back to stem
    0,    6.0, 11.0,   0, 0;       % Retrace stem DOWN
    
    % --- Connection ---
    0,    9.25, 11.0,  0, 0;       % Slide right to bottom-center of 'O'
    
    % --- Letter 'O' ---
    1,    9.25, 14.0,  9.25, 12.5; % CCW Semicircle UP (Right half)
    1,    9.25, 11.0,  9.25, 12.5; % CCW Semicircle DOWN (Left half)
    
    % --- Connection ---
    0,   11.5, 11.0,   0, 0;       % Slide right to 'L'
    
    % --- Letter 'L' ---
    0,   11.5, 14.0,   0, 0;       % Stem UP
    0,   11.5, 11.0,   0, 0;       % Retrace Stem DOWN
    0,   12.5, 11.0,   0, 0;       % Base RIGHT
    
    % --- Connection ---
    0,   13.5, 11.0,   0, 0;       % Slide right to 'I'
    
    % --- Letter 'I' ---
    0,   13.5, 14.0,   0, 0;       % Stem UP
    0,   13.5, 11.0,   0, 0;       % Retrace Stem DOWN
    
    % --- Connection ---
    0,   15.0, 11.0,   0, 0;       % Slide right to 'M'
    
    % --- Letter 'M' ---
    0,   15.0, 14.0,   0, 0;       % Left stem UP
    0,   16.25,11.0,   0, 0;       % Diagonal DOWN-RIGHT to center
    0,   17.5, 14.0,   0, 0;       % Diagonal UP-RIGHT
    0,   17.5, 11.0,   0, 0;       % Right stem DOWN
    
    % --- Connection ---
    0,   18.5, 11.0,   0, 0;       % Slide right to final 'I'
    
    % --- Letter 'I' ---
    0,   18.5, 14.0,   0, 0;       % Stem UP
    0,   18.5, 11.0,   0, 0        % Retrace Stem DOWN
];

% --- GENERATE TRAJECTORY ---
smooth_trajectory = generate_mixed_trajectory(start_pos, segments_polimi, V_average, Ts);
%%
% (Optional) View it before sending to the robot
figure('Name', 'Trajectory Preview');
plot(smooth_trajectory(:,1), smooth_trajectory(:,2), 'b-', 'LineWidth', 2);
axis equal; grid on; title('Hardware-Safe Mixed Trajectory');

% --- 4. HOMING PHASE ---
robot_resting_pos = [12.7, 12.7]; % Dead center of workspace

% Create a simple 1-line segment matrix to home the robot
homing_segment = [0, start_pos(1), start_pos(2), 0, 0];
homing_phase = generate_mixed_trajectory(robot_resting_pos, homing_segment, 2.0, Ts);

% --- 5. COMBINE AND SEND TO SIMULINK ---
safe_trajectory_cm = [homing_phase; smooth_trajectory];

safe_trajectory = safe_trajectory_cm / 100;

[Q_array, safe] = process_trajectory_to_joint_space(safe_trajectory);

Q_dot_array = [0, 0; diff(Q_array) / Ts];

if safe
    disp('Joint reference generated.');
end
