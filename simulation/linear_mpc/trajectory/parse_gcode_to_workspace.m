function waypoints = parse_gcode_to_workspace(filename, varargin)
%PARSE_GCODE_TO_WORKSPACE Read G0/G1 X/Y moves and scale to pantograph workspace.
%
%   waypoints = parse_gcode_to_workspace(filename)
%   waypoints = parse_gcode_to_workspace(filename, 'Center', [0.127 0.127], ...
%       'EnvelopeSize', 0.10, 'DoPlot', true)
%
% This keeps the uploaded script behavior by default:
%   - extracts lines beginning with G0 or G1 containing both X and Y
%   - centers the drawing
%   - scales the maximum dimension to exactly 0.10 m
%   - shifts the drawing center to [0.127, 0.127] m

p = inputParser;
p.addRequired('filename', @(s)ischar(s) || isstring(s));
p.addParameter('Center', [0.127, 0.127], @(x)isnumeric(x) && numel(x)==2);
p.addParameter('EnvelopeSize', 0.10, @(x)isnumeric(x) && isscalar(x) && x>0);
p.addParameter('DoPlot', true, @(x)islogical(x) || isnumeric(x));
p.parse(filename, varargin{:});
center = double(p.Results.Center(:).');
envelopeSize = double(p.Results.EnvelopeSize);
doPlot = logical(p.Results.DoPlot);
filename = char(filename);

fid = fopen(filename, 'r');
if fid == -1
    error('Cannot open G-code file: %s. Put it in the project root/trajectory folder or set cfg.path.gcode.filename.', filename);
end

fprintf('Parsing G-code: %s...\n', filename);
x_raw = [];
y_raw = [];

while ~feof(fid)
    line = strtrim(fgetl(fid));
    if startsWith(line, 'G0') || startsWith(line, 'G1')
        x_tok = regexp(line, 'X([\d\.\-]+)', 'tokens');
        y_tok = regexp(line, 'Y([\d\.\-]+)', 'tokens');
        if ~isempty(x_tok) && ~isempty(y_tok)
            x_raw(end+1, 1) = str2double(x_tok{1}{1}); %#ok<AGROW>
            y_raw(end+1, 1) = str2double(y_tok{1}{1}); %#ok<AGROW>
        end
    end
end
fclose(fid);

if isempty(x_raw)
    error('No valid G0/G1 X/Y coordinates found in the G-code file: %s', filename);
end
fprintf('Successfully extracted %d waypoints.\n', length(x_raw));

x_center_raw = (max(x_raw) + min(x_raw)) / 2;
y_center_raw = (max(y_raw) + min(y_raw)) / 2;
x_raw_centered = x_raw - x_center_raw;
y_raw_centered = y_raw - y_center_raw;

max_width = max(x_raw_centered) - min(x_raw_centered);
max_height = max(y_raw_centered) - min(y_raw_centered);
max_range = max(max_width, max_height);
if max_range <= eps
    error('G-code path has zero width/height after parsing.');
end

scale_factor = envelopeSize / max_range;
X = x_raw_centered * scale_factor + center(1);
Y = y_raw_centered * scale_factor + center(2);
waypoints = [X, Y];

if doPlot
    figure;
    plot(X, Y, 'k-', 'LineWidth', 1.5);
    hold on;
    env_min_x = center(1) - envelopeSize/2;
    env_max_x = center(1) + envelopeSize/2;
    env_min_y = center(2) - envelopeSize/2;
    env_max_y = center(2) + envelopeSize/2;
    plot([env_min_x, env_max_x, env_max_x, env_min_x, env_min_x], ...
         [env_min_y, env_min_y, env_max_y, env_max_y, env_min_y], 'r--', 'LineWidth', 1.5);
    axis equal; grid on;
    title('Parsed G-code Trajectory');
    xlabel('X Workspace (m)'); ylabel('Y Workspace (m)');
    legend('Toolpath', 'Workspace Envelope', 'Location', 'best');
end
end
