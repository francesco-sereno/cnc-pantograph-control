function sols = ik_2d_pantograph_all_solutions(Ex, Ey, Lb, Bx)
% IK_2D_PANTOGRAPH_ALL
% Compute all IK candidates (up to 4) for the 2-DOF pantograph.
%
% Geometry convention:
%   A = [0,0]
%   B = [Bx,0]
%   C lies on circle centered at A of radius Lb
%   D lies on circle centered at B of radius Lb
%   E must satisfy |E-C| = Lb and |E-D| = Lb
%
% For a given E:
%   - left side (A-C-E) has up to 2 solutions for C
%   - right side (B-D-E) has up to 2 solutions for D
% So there are up to 4 joint solutions total.
%
% Output:
%   sols is a struct array with fields:
%       thetaA, thetaB
%       C, D
%       valid
%       leftSign
%       rightSign
%
% Sign convention:
%   leftSign  = sign( (E-A) x (C-A) )
%   rightSign = sign( (E-B) x (D-B) )

    sols = struct('thetaA', {}, 'thetaB', {}, ...
                  'C', {}, 'D', {}, ...
                  'valid', {}, ...
                  'leftSign', {}, 'rightSign', {});

    A = [0, 0];
    B = [Bx, 0];
    E = [Ex, Ey];

    % Distances AE and BE
    m = hypot(Ex - A(1), Ey - A(2));
    n = hypot(Ex - B(1), Ey - B(2));

    % Reachability of each 2-link side
    if (m > 2*Lb) || (n > 2*Lb) || (m < 1e-12) || (n < 1e-12)
        return;
    end

    % ---- Left side: find the two possible C points ----
    % C is intersection of:
    %   circle centered at A radius Lb
    %   circle centered at E radius Lb
    C_candidates = circle_circle_intersections(A, Lb, E, Lb);

    % ---- Right side: find the two possible D points ----
    % D is intersection of:
    %   circle centered at B radius Lb
    %   circle centered at E radius Lb
    D_candidates = circle_circle_intersections(B, Lb, E, Lb);

    if isempty(C_candidates) || isempty(D_candidates)
        return;
    end

    k = 0;
    for i = 1:size(C_candidates,1)
        C = C_candidates(i,:);
        thetaA = atan2(C(2), C(1));

        leftSign = sign2d(E - A, C - A);

        for j = 1:size(D_candidates,1)
            D = D_candidates(j,:);

            % From FK convention:
            % D = [Bx - Lb*sin(thetaB), Lb*cos(thetaB)]
            %
            % Therefore:
            %   Dx - Bx = -Lb*sin(thetaB)
            %   Dy      =  Lb*cos(thetaB)
            %
            % so thetaB = atan2( - (Dx-Bx), Dy ) = atan2(Bx-Dx, Dy)
            thetaB = atan2(Bx - D(1), D(2));

            rightSign = sign2d(E - B, D - B);

            k = k + 1;
            sols(k).thetaA = wrapToPiLocal(thetaA);
            sols(k).thetaB = wrapToPiLocal(thetaB);
            sols(k).C = C;
            sols(k).D = D;
            sols(k).valid = true;
            sols(k).leftSign = leftSign;
            sols(k).rightSign = rightSign;
        end
    end

    % Remove duplicate solutions that can appear at singular cases
    sols = remove_duplicate_solutions(sols, 1e-9);
end


%% ===== helper: circle-circle intersections =====
function P = circle_circle_intersections(c1, r1, c2, r2)
    % Returns 0, 1, or 2 rows [x y]

    dvec = c2 - c1;
    d = hypot(dvec(1), dvec(2));

    if d < 1e-12
        P = [];
        return;
    end

    if d > (r1 + r2) + 1e-12
        P = [];
        return;
    end

    if d < abs(r1 - r2) - 1e-12
        P = [];
        return;
    end

    ex = dvec / d;

    a = (r1^2 - r2^2 + d^2) / (2*d);
    h2 = r1^2 - a^2;
    h2 = max(h2, 0);
    h = sqrt(h2);

    p0 = c1 + a*ex;
    n = [-ex(2), ex(1)];

    p1 = p0 + h*n;
    p2 = p0 - h*n;

    if h < 1e-12
        P = p1;
    else
        P = [p1; p2];
    end
end


%% ===== helper: signed 2D cross product sign =====
function s = sign2d(u, v)
    z = u(1)*v(2) - u(2)*v(1);
    tol = 1e-12;
    if z > tol
        s = 1;
    elseif z < -tol
        s = -1;
    else
        s = 0;
    end
end


%% ===== helper: wrap angle to [-pi, pi] =====
function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end


%% ===== helper: remove duplicates =====
function sols_out = remove_duplicate_solutions(sols_in, tol)
    if isempty(sols_in)
        sols_out = sols_in;
        return;
    end

    keep = true(1, numel(sols_in));
    for i = 1:numel(sols_in)
        if ~keep(i), continue; end
        qi = [sols_in(i).thetaA, sols_in(i).thetaB];
        for j = i+1:numel(sols_in)
            qj = [sols_in(j).thetaA, sols_in(j).thetaB];
            if norm(qi - qj) < tol
                keep(j) = false;
            end
        end
    end

    sols_out = sols_in(keep);
end