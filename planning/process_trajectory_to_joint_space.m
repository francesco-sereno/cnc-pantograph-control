function [Q_target_array, is_safe] = process_trajectory_to_joint_space(cartesian_trajectory, q_start)
    % Converts any 2D Cartesian trajectory into a robot-specific Joint Space array.
    
    if nargin < 2
        q_start = [0; 0];
    end
    
    if size(cartesian_trajectory, 2) ~= 2
        error('Input trajectory must be an [N x 2] array.');
    end
    
    N = size(cartesian_trajectory, 1);
    fprintf('Processing %d waypoints through Inverse Kinematics...\n', N);
    
    % ====== ROBOT PHYSICAL PARAMETERS ======
    Lb = 0.127; 
    Bx = 0.254; 
    assemblyUpper = 1; 
    thA_min = -180; thA_max = 180; 
    thB_min = -180; thB_max = 180;
    useJacobianTest = true;
    singMarginAbs = 1e-3;
    ikFkTol = 1e-8;
    minAcceptableClass = 4;

    % ====== PRE-ALLOCATE ARRAYS ======
    Q_target_array = zeros(N, 2);
    success_array  = false(N, 1);
    status_codes   = zeros(N, 1);

    % ====== THE CRITICAL SEQUENTIAL LOOP ======
    qCur = q_start; 
    
    for i = 1:N
        Ex = cartesian_trajectory(i, 1);
        Ey = cartesian_trajectory(i, 2);
        
        [qSel, succ, code, ~, ~, ~, ~, ~] = ik_single_point(Ex, Ey, qCur, ...
            Lb, Bx, assemblyUpper, thA_min, thA_max, thB_min, thB_max, ...
            useJacobianTest, singMarginAbs, ikFkTol, minAcceptableClass);
            
        Q_target_array(i, :) = qSel.';
        success_array(i)     = succ;
        status_codes(i)      = code;
        
        qCur = qSel;
    end
    
    % ====== VERIFY SAFETY ======
    is_safe = all(success_array);
    if is_safe
        fprintf('SUCCESS: 100%% of the trajectory mapped to Joint Space.\n');
    else
        failed_idx = find(~success_array);
        fprintf('WARNING: IK failed at %d points!\n', length(failed_idx));
        fprintf('First failure at index %d (Status Code: %d)\n', failed_idx(1), status_codes(failed_idx(1)));
        fprintf('Do not run this array on the physical hardware.\n');
    end
end

% =============================================================
% SINGLE POINT IK LOGIC
% =============================================================
function [qSelected, success, statusCode, selectedClass, selectedIndex, candClass, candCode, candQ] = ...
    ik_single_point(Ex, Ey, qCurrent, Lb, Bx, assemblyUpper, ...
    thetaA_min_deg, thetaA_max_deg, thetaB_min_deg, thetaB_max_deg, ...
    useJacobianTest, singMarginAbs, ikFkTol, minAcceptableClass)

    qSelected = qCurrent;
    success = false;
    statusCode = 70;
    selectedClass = 0;
    selectedIndex = 0;
    candClass = zeros(4,1);
    candCode  = zeros(4,1);
    candQ     = NaN(4,2);

    [modeCurValid, ~, modeCur_sL, modeCur_sR] = classify_mode_numeric(...
        qCurrent(1), qCurrent(2), Lb, Bx, assemblyUpper);
        
    if ~modeCurValid
        statusCode = 10;
        return;
    end

    [qAll, qValid] = ik_all_numeric(Ex, Ey, Lb, Bx);
    
    if ~any(qValid)
        statusCode = 20;
        return;
    end

    inLim         = false(4,1);
    fkValid       = false(4,1);
    assemblyMatch = false(4,1);
    sameMode      = false(4,1);
    jacSafe       = false(4,1);
    distQ         = inf(4,1);
    
    for k = 1:4
        if ~qValid(k)
            continue;
        end
        qk = qAll(k,:).';
        candQ(k,:) = qk.';
        
        thA_deg = qk(1) * 180 / pi;
        thB_deg = qk(2) * 180 / pi;
        inLim(k) = (thA_deg >= thetaA_min_deg) && (thA_deg <= thetaA_max_deg) && ...
                   (thB_deg >= thetaB_min_deg) && (thB_deg <= thetaB_max_deg);
                   
        [okFk, Echk] = fk_branch_numeric(qk(1), qk(2), Lb, Bx, assemblyUpper);
        fkValid(k) = okFk;
        
        if okFk
            err = hypot(Echk(1) - Ex, Echk(2) - Ey);
            assemblyMatch(k) = (err <= ikFkTol);
            
            [modeKValid, ~, sLk, sRk] = classify_mode_numeric(qk(1), qk(2), Lb, Bx, assemblyUpper);
            sameMode(k) = modeKValid && (sLk == modeCur_sL) && (sRk == modeCur_sR);
            
            if useJacobianTest
                J = numeric_jacobian_fk_numeric(qk(1), qk(2), Lb, Bx, assemblyUpper);
                detJ = J(1,1)*J(2,2) - J(1,2)*J(2,1);
                jacSafe(k) = isfinite(detJ) && (abs(detJ) >= singMarginAbs);
            else
                jacSafe(k) = true;
            end
        end
        
        dq1 = wrapToPiLocal(qk(1) - qCurrent(1));
        dq2 = wrapToPiLocal(qk(2) - qCurrent(2));
        distQ(k) = hypot(dq1, dq2);
        
        candClass(k) = assign_priority_class_numeric(fkValid(k), assemblyMatch(k), inLim(k), jacSafe(k), sameMode(k));
        candCode(k) = 8*double(inLim(k)) + 4*double(assemblyMatch(k)) + 2*double(jacSafe(k)) + double(sameMode(k));
    end

    assemblyMask = fkValid & assemblyMatch;
    limMask      = fkValid & assemblyMatch & inLim;
    safeMask     = fkValid & assemblyMatch & inLim & jacSafe;
    classMask    = candClass >= minAcceptableClass;
    
    if ~any(assemblyMask)
        statusCode = 30; 
        return;
    end
    if ~any(limMask)
        statusCode = 40; 
        return;
    end
    if ~any(safeMask)
        statusCode = 50; 
        return;
    end
    if ~any(classMask)
        statusCode = 60; 
        return;
    end

    bestClass = 0;
    for k = 1:4
        if classMask(k) && candClass(k) > bestClass
            bestClass = candClass(k);
        end
    end
    
    bestIdx = 0;
    bestDist = inf;
    for k = 1:4
        if classMask(k) && (candClass(k) == bestClass)
            if distQ(k) < bestDist
                bestDist = distQ(k);
                bestIdx = k;
            end
        end
    end
    
    if bestIdx == 0
        statusCode = 70; 
        return;
    end
    
    qSelected = candQ(bestIdx,:).';
    selectedIndex = bestIdx;
    selectedClass = candClass(bestIdx);
    success = true;
    
    switch selectedClass
        case 4
            statusCode = 0;
        case 3
            statusCode = 1;
        case 2
            statusCode = 2;
        case 1
            statusCode = 3;
        otherwise
            success = false; 
            qSelected = qCurrent;
            selectedIndex = 0; 
            selectedClass = 0; 
            statusCode = 70;
    end
end

% =============================================================
% HELPER FUNCTIONS (Expanded for MATLAB Parser Safety)
% =============================================================
function cls = assign_priority_class_numeric(fkValid, assemblyMatch, inLim, jacSafe, sameMode)
    usableBase = fkValid && assemblyMatch && inLim;
    if ~usableBase
        cls = 0;
    elseif jacSafe && sameMode
        cls = 4;
    elseif jacSafe && ~sameMode
        cls = 3;
    elseif ~jacSafe && sameMode
        cls = 2;
    else
        cls = 1; 
    end
end

function [valid, sF, sL, sR] = classify_mode_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper)
    valid = false; 
    sF = 0; 
    sL = 0; 
    sR = 0;
    [okGeom, C, D, E] = fk_geometry_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper);
    if ~okGeom
        return; 
    end
    A = [0.0, 0.0]; 
    B = [Bx, 0.0]; 
    valid = true;
    sF = sign2d(D - C, E - C); 
    sL = sign2d(E - A, C - A); 
    sR = sign2d(E - B, D - B);
end

function [qAll, qValid] = ik_all_numeric(Ex, Ey, Lb, Bx)
    qAll = NaN(4,2); 
    qValid = false(4,1);
    A = [0.0, 0.0]; 
    B = [Bx, 0.0]; 
    E = [Ex, Ey];
    m = hypot(Ex - A(1), Ey - A(2)); 
    n = hypot(Ex - B(1), Ey - B(2));
    
    if (m > 2*Lb) || (n > 2*Lb) || (m < 1e-12) || (n < 1e-12)
        return; 
    end
    
    [Cpts, nC] = circle_circle_intersections_fixed(A, Lb, E, Lb);
    [Dpts, nD] = circle_circle_intersections_fixed(B, Lb, E, Lb);
    
    if (nC == 0) || (nD == 0)
        return; 
    end
    
    k = 0;
    for i = 1:nC
        C = Cpts(i,:); 
        thetaA = atan2(C(2), C(1));
        for j = 1:nD
            D = Dpts(j,:); 
            thetaB = atan2(Bx - D(1), D(2));
            k = k + 1; 
            qAll(k,1) = wrapToPiLocal(thetaA);
            qAll(k,2) = wrapToPiLocal(thetaB); 
            qValid(k) = true;
        end
    end
    
    for i = 1:4
        if ~qValid(i)
            continue; 
        end
        for j = i+1:4
            if ~qValid(j)
                continue; 
            end
            dq1 = wrapToPiLocal(qAll(i,1) - qAll(j,1));
            dq2 = wrapToPiLocal(qAll(i,2) - qAll(j,2));
            if hypot(dq1, dq2) < 1e-9
                qValid(j) = false; 
            end
        end
    end
end

function [okFk, E] = fk_branch_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper)
    [okFk, ~, ~, E] = fk_geometry_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper);
end

function [okGeom, C, D, E] = fk_geometry_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper)
    C = [Lb*cos(thetaA), Lb*sin(thetaA)];
    D = [Bx - Lb*sin(thetaB), Lb*cos(thetaB)];
    E = [NaN, NaN];
    
    [Epts, nE] = circle_circle_intersections_fixed(C, Lb, D, Lb);
    if nE == 0
        okGeom = false; 
        return; 
    end
    if nE == 1
        E = Epts(1,:); 
        okGeom = true; 
        return; 
    end
    
    if assemblyUpper ~= 0
        if Epts(1,2) >= Epts(2,2)
            E = Epts(1,:); 
        else
            E = Epts(2,:); 
        end
    else
        if Epts(1,2) < Epts(2,2)
            E = Epts(1,:); 
        else
            E = Epts(2,:); 
        end
    end
    okGeom = true;
end

function [P, nP] = circle_circle_intersections_fixed(c1, r1, c2, r2)
    P = NaN(2,2); 
    nP = 0;
    dvec = c2 - c1; 
    d = hypot(dvec(1), dvec(2));
    
    if d < 1e-12 || d > (r1 + r2) + 1e-12 || d < abs(r1 - r2) - 1e-12
        return; 
    end
    
    ex = dvec / d; 
    a = (r1*r1 - r2*r2 + d*d) / (2*d);
    h2 = r1*r1 - a*a; 
    
    if h2 < 0.0
        h2 = 0.0; 
    end
    
    h = sqrt(h2);
    p0 = c1 + a*ex; 
    n = [-ex(2), ex(1)];
    p1 = p0 + h*n; 
    p2 = p0 - h*n;
    
    if h < 1e-12
        P(1,:) = p1; 
        nP = 1; 
    else
        P(1,:) = p1; 
        P(2,:) = p2; 
        nP = 2; 
    end
end

function J = numeric_jacobian_fk_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper)
    epsVal = 1e-7;
    [ok0, E0] = fk_branch_numeric(thetaA, thetaB, Lb, Bx, assemblyUpper);
    [okA, EA] = fk_branch_numeric(thetaA + epsVal, thetaB, Lb, Bx, assemblyUpper);
    [okB, EB] = fk_branch_numeric(thetaA, thetaB + epsVal, Lb, Bx, assemblyUpper);
    
    if ~(ok0 && okA && okB)
        J = [NaN, NaN; NaN, NaN]; 
        return; 
    end
    
    dE_dA = (EA - E0) / epsVal; 
    dE_dB = (EB - E0) / epsVal; 
    J = [dE_dA(:), dE_dB(:)];
end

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

function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end