function waypoints = parse_legacy_gcode(filename)
    % Reads a G-code file, extracts X/Y coordinates, and scales them
    % to fit perfectly inside the robot's 10x10 cm workspace.
    
    % 1. Open the G-code file
    fid = fopen(filename, 'r');
    if fid == -1
        error('Cannot open file: %s. Make sure it is in the current folder.', filename);
    end
    
    fprintf('Parsing G-code: %s...\n', filename);
    
    x_raw = [];
    y_raw = [];
    
    % 2. Read the file line-by-line
    while ~feof(fid)
        line = strtrim(fgetl(fid));
        
        % We only care about movement lines: G0 (Rapid) or G1 (Linear feed)
        if startsWith(line, 'G0') || startsWith(line, 'G1')
            
            % Extract the numbers following 'X' and 'Y' using Regular Expressions
            x_tok = regexp(line, 'X([\d\.\-]+)', 'tokens');
            y_tok = regexp(line, 'Y([\d\.\-]+)', 'tokens');
            
            % If both X and Y exist on this line, save them
            if ~isempty(x_tok) && ~isempty(y_tok)
                x_val = str2double(x_tok{1}{1});
                y_val = str2double(y_tok{1}{1});
                
                x_raw(end+1, 1) = x_val;
                y_raw(end+1, 1) = y_val;
            end
        end
    end
    fclose(fid);
    
    if isempty(x_raw)
        error('No valid X/Y coordinates found in the G-code file.');
    end
    fprintf('Successfully extracted %d waypoints.\n', length(x_raw));
    
    % ====== SCALE AND CENTER TO ROBOT WORKSPACE ======
    
    % 3. PERFECT CENTERING
    x_center_raw = (max(x_raw) + min(x_raw)) / 2;
    y_center_raw = (max(y_raw) + min(y_raw)) / 2;
    
    x_raw_centered = x_raw - x_center_raw;
    y_raw_centered = y_raw - y_center_raw;
    
    % 4. SCALE TO 10x10cm ENVELOPE
    max_width = max(x_raw_centered) - min(x_raw_centered);
    max_height = max(y_raw_centered) - min(y_raw_centered);
    max_range = max(max_width, max_height);
    
    % Scale factor to force the maximum dimension to exactly 0.10 meters
    scale_factor = 0.10 / max_range; 
    
    x_scaled = x_raw_centered * scale_factor;
    y_scaled = y_raw_centered * scale_factor;
    
    % 5. SHIFT TO TARGET WORKSPACE (X=0.127, Y=0.127)
    X = x_scaled + 0.127;
    Y = y_scaled + 0.127;
    
    waypoints = [X, Y];
    
    % ====== VISUAL VERIFICATION ======
    figure;
    plot(X, Y, 'k-', 'LineWidth', 1.5);
    hold on;
    
    % Draw the exact 10cm envelope (0.127 ± 0.05)
    env_min = 0.127 - 0.05;
    env_max = 0.127 + 0.05;
    plot([env_min, env_max, env_max, env_min, env_min], ...
         [env_min, env_min, env_max, env_max, env_min], 'r--', 'LineWidth', 1.5);
         
    axis equal; grid on;
    title('Parsed G-code Trajectory');
    xlabel('X Workspace (m)'); ylabel('Y Workspace (m)');
    legend('Toolpath', '10cm Envelope', 'Location', 'best');
end
