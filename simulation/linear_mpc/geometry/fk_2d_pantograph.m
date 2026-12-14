function [geom, isValid] = fk_2d_pantograph(theta_A, theta_B, Lb, Bx)
% FK_2D_PANTOGRAPH
% Forward kinematics for the 2-DOF pantograph robot.
%
% Inputs:
%   theta_A : angle at A [rad], measured from +x, CCW positive
%   theta_B : angle at B [rad], measured from +y, CCW positive
%   Lb      : bar length
%   Bx      : base spacing between A and B
%
% Outputs:
%   geom    : structure with points A,B,C,D,M,E_upper,E_lower and scalars p,h
%   isValid : true if geometry is feasible (the circles intersect)

    % Fixed base points
    A = [0, 0];
    B = [Bx, 0];

    % First-link endpoints using the standardized convention
    C = [Lb*cos(theta_A),  Lb*sin(theta_A)];
    D = [Bx - Lb*sin(theta_B),  Lb*cos(theta_B)];

    % Vector from C to D
    r = D - C;
    rx = r(1);
    ry = r(2);
    p = hypot(rx, ry);

    % Midpoint of CD
    M = 0.5*(C + D);

    % Check feasibility of circle intersection
    if p > 2*Lb || p < 1e-12
        isValid = false;

        geom.A = A;
        geom.B = B;
        geom.C = C;
        geom.D = D;
        geom.M = M;
        geom.p = p;
        geom.h = NaN;
        geom.E_upper = [NaN, NaN];
        geom.E_lower = [NaN, NaN];
        return;
    end

    % Distance from midpoint to each circle intersection
    h = sqrt(max(Lb^2 - (p^2)/4, 0));

    % Unit normal to CD
    n_hat = [-ry/p, rx/p];

    % Two possible intersections
    E_upper = M + h*n_hat;
    E_lower = M - h*n_hat;

    isValid = true;

    geom.A = A;
    geom.B = B;
    geom.C = C;
    geom.D = D;
    geom.M = M;
    geom.p = p;
    geom.h = h;
    geom.E_upper = E_upper;
    geom.E_lower = E_lower;
end