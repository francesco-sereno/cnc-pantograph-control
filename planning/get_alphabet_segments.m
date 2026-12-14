function [segments, true_start, W] = get_alphabet_segments(letter, start_pos, height)
    % Generates parameterized continuous-path segments for A-Z.
    % Inputs:
    %   letter:    Single character (A-Z)
    %   start_pos: [X, Y] bottom-left bounding box coordinate
    %   height:    Height of the letter in cm
    % Outputs:
    %   segments:   Trajectory matrix [Type, X, Y, Cx, Cy]
    %   true_start: The exact physical coordinate the robot starts at
    %   W:          The width of the generated letter (useful for spacing!)
    
    X0 = start_pos(1);
    Y0 = start_pos(2);
    H  = height;
    
    % Default widths for the font
    W = 0.6 * H;  
    R = 0.25 * H; % Default small radius
    
    switch upper(letter)
        case 'A'
            true_start = [X0, Y0];
            segments = [
                0, X0+0.5*W,  Y0+H,     0, 0;  % Diag UP to peak
                0, X0+W,      Y0,       0, 0;  % Diag DOWN right
                0, X0+0.75*W, Y0+0.5*H, 0, 0;  % Retrace UP left to crossbar
                0, X0+0.25*W, Y0+0.5*H, 0, 0   % Crossbar LEFT
            ];
            
        case 'B'
            true_start = [X0, Y0];
            segments = [
                0,  X0,      Y0+H,      0, 0;             % Stem UP
                0,  X0+W-R,  Y0+H,      0, 0;             % Top horiz RIGHT
                -1, X0+W-R,  Y0+0.5*H,  X0+W-R, Y0+0.75*H;% CW top belly
                0,  X0,      Y0+0.5*H,  0, 0;             % Horiz LEFT to stem
                0,  X0+W-R,  Y0+0.5*H,  0, 0;             % Retrace RIGHT
                -1, X0+W-R,  Y0,        X0+W-R, Y0+0.25*H;% CW bottom belly
                0,  X0,      Y0,        0, 0              % Horiz LEFT to start
            ];
            
        case 'C'
            R_C = 0.5 * H;
            true_start = [X0+W, Y0+H];
            segments = [
                0, X0+R_C, Y0+H, 0, 0;              % Top lip LEFT
                1, X0+R_C, Y0,   X0+R_C, Y0+0.5*H;  % CCW left curve DOWN
                0, X0+W,   Y0,   0, 0               % Bottom lip RIGHT
            ];
            
        case 'D'
            R_D = 0.5 * H;
            true_start = [X0, Y0];
            segments = [
                0,  X0,       Y0+H, 0, 0;             % Stem UP
                0,  X0+W-R_D, Y0+H, 0, 0;             % Top horiz RIGHT
                -1, X0+W-R_D, Y0,   X0+W-R_D, Y0+0.5*H; % CW right belly DOWN
                0,  X0,       Y0,   0, 0              % Bottom horiz LEFT
            ];
            
        case 'E'
            true_start = [X0+W, Y0];
            segments = [
                0, X0,   Y0,       0, 0;  % Bottom LEFT
                0, X0,   Y0+H,     0, 0;  % Stem UP
                0, X0+W, Y0+H,     0, 0;  % Top RIGHT
                0, X0,   Y0+H,     0, 0;  % Retrace LEFT
                0, X0,   Y0+0.5*H, 0, 0;  % Stem DOWN to mid
                0, X0+W, Y0+0.5*H, 0, 0   % Mid RIGHT
            ];
            
        case 'F'
            true_start = [X0, Y0];
            segments = [
                0, X0,   Y0+H,     0, 0;  % Stem UP
                0, X0+W, Y0+H,     0, 0;  % Top RIGHT
                0, X0,   Y0+H,     0, 0;  % Retrace LEFT
                0, X0,   Y0+0.5*H, 0, 0;  % Stem DOWN to mid
                0, X0+W, Y0+0.5*H, 0, 0   % Mid RIGHT
            ];
            
        case 'G'
            R_C = 0.5 * H;
            true_start = [X0+W, Y0+H];
            segments = [
                0, X0+R_C,   Y0+H,     0, 0;              % Top lip LEFT
                1, X0+R_C,   Y0,       X0+R_C, Y0+0.5*H;  % CCW left curve DOWN
                0, X0+W,     Y0,       0, 0;              % Bottom lip RIGHT
                0, X0+W,     Y0+0.4*H, 0, 0;              % Stem UP
                0, X0+0.5*W, Y0+0.4*H, 0, 0               % Crossbar LEFT
            ];
            
        case 'H'
            true_start = [X0, Y0];
            segments = [
                0, X0,   Y0+H,     0, 0; % Left stem UP
                0, X0,   Y0+0.5*H, 0, 0; % Retrace DOWN
                0, X0+W, Y0+0.5*H, 0, 0; % Crossbar RIGHT
                0, X0+W, Y0+H,     0, 0; % Right stem UP
                0, X0+W, Y0,       0, 0  % Right stem DOWN
            ];
            
        case 'I'
            W = 0.1 * H; % Narrow width
            true_start = [X0, Y0];
            segments = [
                0, X0, Y0+H, 0, 0; % Stem UP
                0, X0, Y0,   0, 0  % Retrace DOWN
            ];
            
        case 'J'
            W = 0.5 * H; 
            R_J = 0.25 * H;
            true_start = [X0, Y0+0.5*H];
            segments = [
                0, X0,       Y0+R_J, 0, 0;                % Left drop DOWN
                1, X0+2*R_J, Y0+R_J, X0+R_J, Y0+R_J;      % CCW bottom curve
                0, X0+W,     Y0+H,   0, 0                 % Right stem UP
            ];
            
        case 'K'
            true_start = [X0, Y0];
            segments = [
                0, X0,   Y0+H,     0, 0; % Stem UP
                0, X0,   Y0+0.5*H, 0, 0; % Retrace DOWN
                0, X0+W, Y0+H,     0, 0; % Diag UP-RIGHT
                0, X0,   Y0+0.5*H, 0, 0; % Retrace Diag DOWN-LEFT
                0, X0+W, Y0,       0, 0  % Diag DOWN-RIGHT
            ];
            
        case 'L'
            W = 0.5 * H;
            true_start = [X0, Y0+H];
            segments = [
                0, X0,   Y0, 0, 0; % Stem DOWN
                0, X0+W, Y0, 0, 0  % Base RIGHT
            ];
            
        case 'M'
            W = 0.8 * H; % Wide
            true_start = [X0, Y0];
            segments = [
                0, X0,       Y0+H,     0, 0; % Left stem UP
                0, X0+0.5*W, Y0+0.2*H, 0, 0; % Diag DOWN center
                0, X0+W,     Y0+H,     0, 0; % Diag UP right
                0, X0+W,     Y0,       0, 0  % Right stem DOWN
            ];
            
        case 'N'
            true_start = [X0, Y0];
            segments = [
                0, X0,   Y0+H, 0, 0; % Left stem UP
                0, X0+W, Y0,   0, 0; % Diag DOWN right
                0, X0+W, Y0+H, 0, 0; % Right stem UP
                0, X0+W, Y0,   0, 0  % Retrace DOWN
            ];
            
        case 'O'
            Cx = X0 + 0.5*W; 
            Cy = Y0 + 0.5*H;
            true_start = [Cx, Y0]; % Start at bottom center
            segments = [
                1, Cx, Y0+H, Cx, Cy; % CCW Right half UP
                1, Cx, Y0,   Cx, Cy  % CCW Left half DOWN
            ];
            
        case 'P'
            true_start = [X0, Y0];
            segments = [
                0,  X0,      Y0+H,      0, 0;
                0,  X0+W-R,  Y0+H,      0, 0;
                -1, X0+W-R,  Y0+0.5*H,  X0+W-R, Y0+0.75*H; 
                0,  X0,      Y0+0.5*H,  0, 0;
                0,  X0,      Y0,        0, 0
            ];
            
        case 'Q'
            Cx = X0 + 0.5*W; 
            Cy = Y0 + 0.5*H;
            true_start = [Cx, Y0]; 
            segments = [
                1, Cx,       Y0+H,     Cx, Cy; 
                1, Cx,       Y0,       Cx, Cy; 
                0, X0+0.6*W, Y0+0.4*H, 0, 0;    % Move to tail start
                0, X0+W,     Y0,       0, 0     % Tail DOWN-RIGHT
            ];
            
        case 'R'
            true_start = [X0, Y0];
            segments = [
                0,  X0,      Y0+H,      0, 0;
                0,  X0+W-R,  Y0+H,      0, 0;
                -1, X0+W-R,  Y0+0.5*H,  X0+W-R, Y0+0.75*H; 
                0,  X0,      Y0+0.5*H,  0, 0;
                0,  X0+W,    Y0,        0, 0    % Leg DOWN-RIGHT
            ];
            
        case 'S'
            true_start = [X0+W, Y0+H];
            segments = [
                0, X0,   Y0+H,     0, 0; % Top LEFT
                0, X0,   Y0+0.5*H, 0, 0; % Top stem DOWN
                0, X0+W, Y0+0.5*H, 0, 0; % Mid RIGHT
                0, X0+W, Y0,       0, 0; % Bottom stem DOWN
                0, X0,   Y0,       0, 0  % Bottom LEFT
            ];
            
        case 'T'
            true_start = [X0, Y0+H];
            segments = [
                0, X0+W,     Y0+H, 0, 0; % Crossbar RIGHT
                0, X0+0.5*W, Y0+H, 0, 0; % Retrace LEFT to mid
                0, X0+0.5*W, Y0,   0, 0  % Stem DOWN
            ];
            
        case 'U'
            true_start = [X0, Y0+H];
            R_U = 0.5*W;
            segments = [
                0, X0,   Y0+R_U, 0, 0;                  % Left stem DOWN
                1, X0+W, Y0+R_U, X0+0.5*W, Y0+R_U;      % CCW bottom curve
                0, X0+W, Y0+H,   0, 0;                  % Right stem UP
                0, X0+W, Y0,     0, 0                   % Retrace DOWN
            ];
            
        case 'V'
            true_start = [X0, Y0+H];
            segments = [
                0, X0+0.5*W, Y0,   0, 0; % Diag DOWN
                0, X0+W,     Y0+H, 0, 0  % Diag UP
            ];
            
        case 'W'
            W = 0.8 * H; % Wide
            true_start = [X0, Y0+H];
            segments = [
                0, X0+0.25*W, Y0,       0, 0; % Diag DOWN
                0, X0+0.5*W,  Y0+0.8*H, 0, 0; % Diag UP mid
                0, X0+0.75*W, Y0,       0, 0; % Diag DOWN mid
                0, X0+W,      Y0+H,     0, 0  % Diag UP right
            ];
            
        case 'X'
            true_start = [X0, Y0];
            segments = [
                0, X0+W,     Y0+H,     0, 0; % Diag UP-RIGHT
                0, X0+0.5*W, Y0+0.5*H, 0, 0; % Retrace to center
                0, X0,       Y0+H,     0, 0; % Diag UP-LEFT
                0, X0+W,     Y0,       0, 0  % Diag DOWN-RIGHT
            ];
            
        case 'Y'
            true_start = [X0, Y0+H];
            segments = [
                0, X0+0.5*W, Y0+0.5*H, 0, 0; % Diag DOWN-RIGHT
                0, X0+W,     Y0+H,     0, 0; % Diag UP-RIGHT
                0, X0+0.5*W, Y0+0.5*H, 0, 0; % Retrace to center
                0, X0+0.5*W, Y0,       0, 0  % Stem DOWN
            ];
            
        case 'Z'
            true_start = [X0, Y0+H];
            segments = [
                0, X0+W, Y0+H, 0, 0; % Top RIGHT
                0, X0,   Y0,   0, 0; % Diag DOWN-LEFT
                0, X0+W, Y0,   0, 0  % Bottom RIGHT
            ];
            
        otherwise
            error('Character %s not supported.', letter);
    end
end