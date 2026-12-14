% =========================================================================
% WORD GENERATOR
% =========================================================================
Ts = 0.002;
V_average = 1.5; 

word = 'Q';          % Type any word!
letter_height = 10.0;     % 4cm tall
start_cursor = [10.0, 7.7]; % Where the word begins
letter_spacing = 1.0;    % 1cm gap between letters

master_trajectory = [];

% 1. Loop through each letter in the word
for i = 1:length(word)
    char_to_draw = word(i);
    
    if char_to_draw == ' '
        % If it's a space, just move the cursor forward
        start_cursor(1) = start_cursor(1) + (0.6 * letter_height) + letter_spacing;
        continue;
    end
    
    % Get the segments and width for this letter
    [segments, true_start, W] = get_alphabet_segments(char_to_draw, start_cursor, letter_height);
    
    % Generate the minimum-jerk trajectory for this letter
    letter_traj = generate_mixed_trajectory(true_start, segments, V_average, Ts);
    
    % --- THE SLIDE CONNECTION (Don't lift the pen!) ---
    if i > 1
        % Draw a straight line from the end of the previous letter to the start of this one
        prev_end = master_trajectory(end, :);
        slide_segment = [0, true_start(1), true_start(2), 0, 0];
        slide_traj = generate_mixed_trajectory(prev_end, slide_segment, V_average, Ts);
        master_trajectory = [master_trajectory; slide_traj];
    end
    
    % Append the letter to the master trajectory
    master_trajectory = [master_trajectory; letter_traj];
    
    % Move the cursor to the right for the next letter!
    start_cursor(1) = start_cursor(1) + W + letter_spacing;
end

% 2. Universal Homing Phase
robot_resting_pos = [12.7, 12.7]; 
actual_start_X = master_trajectory(1, 1);
actual_start_Y = master_trajectory(1, 2);

homing_segment = [0, actual_start_X, actual_start_Y, 0, 0];
homing_phase = generate_mixed_trajectory(robot_resting_pos, homing_segment, 2.0, Ts);

% 3. Send to Hardware
safe_trajectory_cm = [homing_phase; master_trajectory];
safe_trajectory = safe_trajectory_cm / 100;

[Q_array, safe] = process_trajectory_to_joint_space(safe_trajectory);

if safe
    fprintf('The word "%s" mapped successfully! Ready for hardware.\n', word);
end
