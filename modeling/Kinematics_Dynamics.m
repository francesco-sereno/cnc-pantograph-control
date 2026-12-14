clc
clear all

%%
% 1. DIRECT KINEMATICS

syms thetaA thetaB L real
d = 2*L;

% Sines and cosines computed only once to optimize the calculations
sA = sin(thetaA); 
cA = cos(thetaA);
sB = sin(thetaB); 
cB = cos(thetaB);

% 1.1 Elbows coordinates (C and D)
Cx = L * cA;
Cy = L * sA;
Dx = d + L * sB;
Dy = L * cB;

% 1.2 Distance between the elbows (p)
p2 = (Dx - Cx)^2 + (Dy - Cy)^2;
p = sqrt(p2);

% 1.3 Additional angles (alpha and beta) useful to find the End Effector position
s_alpha = sqrt(1 - p2/4/L^2); % NOTE: s_alpha is always positive, in this case we're dealing with the elbow-up configuration. If we put a minus the configuration is the opposite
c_alpha = p/2/L;
s_beta = (Dy - Cy)/p;
c_beta = (Dx - Cx)/p;
s_alphabeta = s_alpha*c_beta + c_alpha*s_beta;
c_alphabeta = c_alpha*c_beta - s_alpha*s_beta;

% 1.4 End-Effector position (x and y)
x = Cx + L * c_alphabeta;
y = Cy + L * s_alphabeta;

% 1.5 Simplification of the expressions
x_final = simplify(x);
y_final = simplify(y);

% Print the results
fprintf('Explicit formula for X:\n');
disp(x_final);
fprintf('\nExplicit formula for Y:\n');
disp(y_final);

disp('X optimized:');
disp(subs(x_final, L, 0.127));

disp('Y optimized:');
disp(subs(y_final, L, 0.127));

%%
% 2. JACOBIAN

% 2.1 Definition of the Position vector (Pos)
Pos = [x_final; y_final];

% 2.2 Jacobian computation
J = jacobian(Pos, [thetaA, thetaB]);
detJ = simplify(det(J));
detJ = subs(detJ, L, 0.127);

%%
% 3. PLOT OF THE SINGULARITIES IN THE JOINT SPACE (thetaA and thetaB)

% Define intervals
thetaA = linspace   (-pi/2, pi/2, 800);
thetaB = linspace(-pi/2, pi/2, 800);
[T_A, T_B] = meshgrid(thetaA, thetaB);

detJ_fun = matlabFunction(detJ);

% Numerically calculate detJ at each point
Z = arrayfun(@(a,b) detJ_fun(a,b), T_A, T_B);  % Evaluate the scalar determinant on the grid.

% If small imaginary parts appear due to rounding:
Z = real(Z);

% Dimension control
assert(isequal(size(T_A), size(Z)));

% Plot the curve detJ = 0
figure
contour(T_A, T_B, Z, [0 0], 'r', 'LineWidth', 1.5)
xlabel('\theta_A'), ylabel('\theta_B')
title('Singularities: detJ = 0')
axis tight, grid on

%%
% 1. Set tolerance and resolution.
tol_safe = 1e-4; % Minimum separation from the singular locus in determinant units.
risoluzione = 1600;

% 2. Find an operating rectangle.
[tA_min, tA_max, tB_min, tB_max] = find_operating_space(detJ_fun, tol_safe, risoluzione);

% 3. Print angular bounds.
fprintf('Operating rectangle:\n');
fprintf('Theta A: [%.4f, %.4f] rad\n', tA_min, tA_max);
fprintf('Theta B: [%.4f, %.4f] rad\n', tB_min, tB_max);

% 4. Compare the rectangle with the singular locus.
figure;
t_axis = linspace(-pi/2, pi/2, risoluzione);
[TA_grid, TB_grid] = meshgrid(t_axis, t_axis);
contour(TA_grid, TB_grid, real(detJ_fun(TA_grid, TB_grid)), [0 0], 'r'); hold on;
rectangle('Position', [tA_min, tB_min, tA_max-tA_min, tB_max-tB_min], 'EdgeColor', 'b', 'LineWidth', 2);
title('Operating region and singularities');
grid on;
%%
%% 4. OPTIMIZED PLOT OF SINGULARITIES (CARTESIAN SPACE)
L_val = 0.127;
d_val = 2 * L_val;

% 4.1 Vectorize the coordinate and determinant functions.
% Evaluate entire coordinate arrays at once.
x_fun = matlabFunction(subs(x_final, L, L_val));
y_fun = matlabFunction(subs(y_final, L, L_val));
detJ_fun = matlabFunction(subs(detJ, L, L_val));

% 4.2 Generate the reachable point cloud.
[T_A_dense, T_B_dense] = meshgrid(linspace(-pi/2, pi/2, 400), linspace(-pi/2, pi/2, 400));
X_ws = x_fun(T_A_dense, T_B_dense);
Y_ws = y_fun(T_A_dense, T_B_dense);

% 4.3 Extract singularities in joint coordinates.
% Trace the zero contour on the uniform joint grid
% before projecting it into the Cartesian plane.
res_sing = 800;
t_vec = linspace(-pi/2, pi/2, res_sing);
[TA_s, TB_s] = meshgrid(t_vec, t_vec);
Z_s = real(detJ_fun(TA_s, TB_s));

% Each contour contains pairs of joint angles.
C = contourc(t_vec, t_vec, Z_s, [0 0]);

% 4.4 Plotting
figure('Name', 'Cartesian Singularities Map', 'Color', 'w');
hold on;

% Show the workspace in the background.
plot(X_ws(:), Y_ws(:), '.', 'Color', [0.9 0.9 0.9], 'HandleVisibility', 'off');

% Map each contour segment into Cartesian coordinates.
% Read the segment length from each contour header.
k = 1;
while k < size(C, 2)
    num_points = C(2, k);
    tA_points = C(1, k+1 : k+num_points);
    tB_points = C(2, k+1 : k+num_points);
    
    % Apply forward kinematics to the contour points.
    X_sing = x_fun(tA_points, tB_points);
    Y_sing = y_fun(tA_points, tB_points);
    
    plot(X_sing, Y_sing, 'r', 'LineWidth', 2);
    k = k + num_points + 1;
end

% 4.5 Show both motor axes.
plot(0, 0, 'ko', 'MarkerFaceColor', 'k', 'DisplayName', 'Motor A');
plot(d_val, 0, 'ko', 'MarkerFaceColor', 'k', 'DisplayName', 'Motor B');

xlabel('X [m]'); ylabel('Y [m]');
title('Cartesian singularities');
axis equal; grid on;
legend('Singularities (detJ=0)', 'Location', 'northeast');
hold off;

%%
% 5. STUDY TO OBTAIN THE TOTAL INERTIA MATRIX OF THE SYSTEM

syms thetaA thetaB thetaA_dot thetaB_dot m L real

% 5.1 Definition of the angles of the two arms that join in the end effector
%   thetaC = alpha + beta;  thetaD = alpha - beta;
sC = s_alpha*c_beta + c_alpha*s_beta;
cC = c_alpha*c_beta - s_alpha*s_beta;
sD = s_alpha*c_beta - c_alpha*s_beta;
cD = c_alpha*c_beta + s_alpha*s_beta;

% 5.2 Position of the center of mass of arm 2
G2 = [Cx + L/2 * cC; Cy + L/2 * sC];
G2 = simplify(G2);

% 5.3 Position of the center of mass of arm 3
G3 = [Dx - L/2 * cD; Dy + L/2 * sD];
G3 = simplify(G3);

% 5.4 Jacobians of G2 and G3
J_G2 = jacobian(G2, [thetaA, thetaB]);
J_G3 = jacobian(G3, [thetaA, thetaB]);

% 5.5 Velocities computation
theta_dot = [thetaA_dot, thetaB_dot];

v_G2 = J_G2 * theta_dot.';
v_G3 = J_G3 * theta_dot.';

%%
% 5.5 Derivative of thetaC and thetaD
%J_thetaC = jacobian(thetaC, [thetaA, thetaB]);
%J_thetaD = jacobian(thetaD, [thetaA, thetaB]);
J_thetaC = cC * jacobian(sC, [thetaA, thetaB]) - sC * jacobian(cC, [thetaA, thetaB]);
J_thetaC = simplify(J_thetaC);

J_thetaD = cD * jacobian(sD, [thetaA, thetaB]) - sD * jacobian(cD, [thetaA, thetaB]);
J_thetaD = simplify(J_thetaD);

thetaC_dot = J_thetaC * theta_dot.';
thetaD_dot = J_thetaD * theta_dot.';

% 5.6 Inertia Matrix computation

%Jbar = m * L^2 / 12;
Jbar = 8.74e-5;
%Jlink = Jbar + m * L^2 / 4;
Jlink = 4.41e-4;

%Ek = 0.5*(Jlink * thetaA_dot^2 + Jlink * thetaB_dot^2 + m * v_G2.' * v_G2 + m * v_G3.' * v_G3 + Jbar * thetaC_dot^2 + Jbar * thetaD_dot^2);

% Contribution of rotating arms (joints A and B are direct, J is identity)
Jeq_A = 0.003452363425254; % Calculated experimentally from the obtained model
Jeq_B = 0.003635291592129; % Calculated experimentally from the obtained model
J0 = 0.00183888125;        % Diagonal value of M matrix around zero without considering rotor + gear train inertia
Jm_A = Jeq_A - J0;
Jm_B = Jeq_B - J0;
M_fixed = diag([Jlink + Jm_A, Jlink + Jm_B]);

% Passive arms contribution (translation + rotation)
M_moving = m*(J_G2.'*J_G2) + m*(J_G3.'*J_G3) + Jbar*(J_thetaC.'*J_thetaC) + Jbar*(J_thetaD.'*J_thetaD);

M_total = M_fixed + M_moving;
% Put the values of m and L in the equations
M = subs(M_total, [m, L], [0.065, 0.127]);

% 5.7 Generation of optimized equations
% Export an optimized function with common subexpressions factored out.
% Keep symbolic exports away from the implementation used by the controller.
exportDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'generated');
if ~isfolder(exportDir), mkdir(exportDir); end
matlabFunction(M, 'File', fullfile(exportDir, 'derived_inertia'), 'Vars', {thetaA, thetaB}, 'Optimize', true);

% 5.8 Extract the inertia matrix entries.
M11 = M_total(1,1);
M22 = M_total(2,2);
M12 = M_total(1,2);
M21 = M_total(2,1);

% Verify that M12 = M21
diff = M12 - M21;

%%
M_func = matlabFunction(M, 'Vars', {thetaA, thetaB});
% Evaluate M for a given pair of joint angles.
current_M = M_func(0, 0);
