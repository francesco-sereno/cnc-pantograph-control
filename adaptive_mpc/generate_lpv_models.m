%% ============================================================
% LPV MODEL GENERATION
%% ============================================================
clear
clc

Ts = 0.002;

%% GRID
thetaA_grid = linspace(-40*pi/180, 40*pi/180, 9);
thetaB_grid = linspace(-40*pi/180, 40*pi/180, 9);
[THA, THB] = ndgrid(thetaA_grid, thetaB_grid);
N = numel(THA);

%% CREATE EMPTY ARRAY
% Preallocate with the correct dimensions for augmented_lpv_model:
% A: 4x4 | B: 4x4 | C: 2x4 (Tracking 2 positions) | D: 2x4
sysArray = repmat( ...
    ss(zeros(4,4), zeros(4,4), zeros(2,4), zeros(2,4), Ts), ...
    [1 1 N]);

%% GENERATE MODELS
for k = 1:N
    % 1. Create the state vector for the current grid point
    % (Velocities are set to 0 as they don't affect the inertia matrix)
    x_k = [THA(k); THB(k); 0; 0];
    
    % 2. Call the unified function to get the discrete matrices
    model = augmented_lpv_model(x_k);
    
    % 3. Extract and force real matrices
    A = real(model.A);
    B = real(model.B);
    C = real(model.C);
    D = real(model.D);
    
    % 4. Remove numerical garbage (round near-zero values to 0)
    A(abs(A) < 1e-14) = 0;
    B(abs(B) < 1e-14) = 0;
    C(abs(C) < 1e-14) = 0;
    D(abs(D) < 1e-14) = 0;
    
    % 5. Rebuild the clean state-space system
    sys_temp = ss(A, B, C, D, Ts);
    
    % 6. Tag the inputs so the LPV Block understands the physics!
    % Inputs 1,2 = Motors (Manipulated Variables)
    % Inputs 3,4 = Static Friction (Unmeasured Disturbances)
    sys_temp = setmpcsignals(sys_temp, 'MV', [1, 2], 'UD', [3, 4]);
    
    % 7. Store in the array
    sysArray(:,:,k) = sys_temp;
end

%% SAMPLING GRID
% Attach the grid data so the LPV block knows how to interpolate
sysArray.SamplingGrid = struct( ...
    'thetaA', THA(:), ...
    'thetaB', THB(:));

%% SAVE
exportDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'generated');
if ~isfolder(exportDir), mkdir(exportDir); end
save(fullfile(exportDir,'lpv_models.mat'), ...
    'sysArray', ...
    'thetaA_grid', ...
    'thetaB_grid');

disp('LPV models successfully generated and saved to lpv_models.mat!');
