function result = ik_select_mode_aware_advanced(Ex, Ey, qCurrent, prm)
% IK_SELECT_MODE_AWARE_DIAGNOSTIC
% Diagnostic, mode-aware IK selector for 2-DOF pantograph.
%
% Purpose:
%   - evaluate ALL IK candidates fully
%   - preserve per-candidate test results
%   - classify each candidate into a priority class
%   - choose the best admissible candidate based on class then distQ
%
% Required fields in prm:
%   prm.Lb
%   prm.Bx
%   prm.assemblyChoice       % 'upper' or 'lower'
%   prm.thetaA_lim_deg       % [min max]
%   prm.thetaB_lim_deg       % [min max]
%   prm.useJacobianTest      % true/false
%   prm.singMarginAbs        % scalar threshold on abs(detJ) -> default 1e-3
%   prm.colCosThreshold      % scalar threshold on cosine of columns of J -> default 0.97
%   prm.ikFkTol              % e.g. 1e-8 (default) 
%   prm.minAcceptableClass   % usually 4 or 3
%
% Optional fields in prm:
%   prm.preferSameMode       % not needed for class-based selection, kept for compatibility
%
% Output:
%   result.success
%   result.statusCode
%   result.statusText
%   result.qSelected
%   result.selectedCandidateIndex
%   result.selectedClass
%   result.currentMode
%   result.candidateTable    % struct array, one row per IK candidate
%
% Priority classes:
%   4 = assemblyMatch & inJointLimits & jacobianSafe & sameMode
%   3 = assemblyMatch & inJointLimits & jacobianSafe & ~sameMode
%   2 = assemblyMatch & inJointLimits & ~jacobianSafe & sameMode
%   1 = assemblyMatch & inJointLimits & ~jacobianSafe & ~sameMode
%   0 = otherwise unusable
%
% Recommended:
%   prm.minAcceptableClass = 4   -> only strict same-mode safe solutions
%   prm.minAcceptableClass = 3   -> allow safe other-mode fallback
%
% Notes:
%   - fkValid and eErr are also computed as internal consistency checks
%   - class assignment REQUIRES fkValid and assemblyMatch and inJointLimits
%
% Dependencies expected on path:
%   classify_mode_2d_pantograph.m
%   ik_2d_pantograph_all_solutions.m
%   fk_2d_pantograph.m
%   pantograph_numeric_jacobian_fk.m

    % -----------------------------
    % defaults / basic checks
    % -----------------------------
    if ~isfield(prm, 'ikFkTol')
        prm.ikFkTol = 1e-8;
    end
    if ~isfield(prm, 'minAcceptableClass')
        prm.minAcceptableClass = 4;
    end
    if ~isfield(prm, 'preferSameMode')
        prm.preferSameMode = true; %#ok<NASGU>
    end
    if ~isfield(prm, 'useJacobianTest')
        prm.useJacobianTest = true;
    end
    if ~isfield(prm, 'singMarginAbs')
        prm.singMarginAbs = 1e-3;
    end
    if ~isfield(prm, 'colCosThreshold')
        prm.colCosThreshold = 0.97;
    end

    % -----------------------------
    % initialize result
    % -----------------------------
    result.success = false;
    result.statusCode = -999;
    result.statusText = 'Uninitialized';
    result.qSelected = [NaN, NaN];
    result.selectedCandidateIndex = NaN;
    result.selectedClass = NaN;
    result.currentMode = struct( ...
        'valid', false, ...
        'sF', NaN, ...
        'sL', NaN, ...
        'sR', NaN, ...
        'E', [NaN, NaN], ...
        'C', [NaN, NaN], ...
        'D', [NaN, NaN]);
    result.candidateTable = struct([]);

    % -----------------------------
    % Step 0: validate current q and classify current mode
    % -----------------------------
    modeCur = classify_mode_2d_pantograph( ...
        qCurrent(1), qCurrent(2), prm.Lb, prm.Bx, prm.assemblyChoice);

    result.currentMode = modeCur;

    if ~modeCur.valid
        result.statusCode = 10;
        result.statusText = 'Current q is not a valid closed-chain FK configuration.';
        return;
    end

    % -----------------------------
    % Step 1: compute all IK candidates
    % -----------------------------
    allSols = ik_2d_pantograph_all_solutions(Ex, Ey, prm.Lb, prm.Bx);

    if isempty(allSols)
        result.statusCode = 20;
        result.statusText = 'No IK solutions exist for E_des in the broad kinematic sense.';
        return;
    end

    % -----------------------------
    % Step 2: evaluate every candidate fully
    % -----------------------------
    cand = repmat(emptyCandidateRow(), 1, numel(allSols));

    for k = 1:numel(allSols)
        q = [allSols(k).thetaA, allSols(k).thetaB];
        thA_deg = rad2deg(q(1));
        thB_deg = rad2deg(q(2));

        cand(k).candidateIndex = k;
        cand(k).q = q;
        cand(k).thetaA_deg = thA_deg;
        cand(k).thetaB_deg = thB_deg;

        cand(k).ikValid = logical(allSols(k).valid);
        cand(k).ikLeftSign = allSols(k).leftSign;
        cand(k).ikRightSign = allSols(k).rightSign;
        cand(k).C_ik = allSols(k).C;
        cand(k).D_ik = allSols(k).D;

        % Joint limits
        cand(k).inJointLimits = ...
            (thA_deg >= prm.thetaA_lim_deg(1)) && ...
            (thA_deg <= prm.thetaA_lim_deg(2)) && ...
            (thB_deg >= prm.thetaB_lim_deg(1)) && ...
            (thB_deg <= prm.thetaB_lim_deg(2));

        % FK consistency check
        [g, ok] = fk_2d_pantograph(q(1), q(2), prm.Lb, prm.Bx);
        cand(k).fkValid = ok;

        if ok
            switch lower(prm.assemblyChoice)
                case 'upper'
                    Echk = g.E_upper;
                case 'lower'
                    Echk = g.E_lower;
                otherwise
                    error('assemblyChoice must be ''upper'' or ''lower''.');
            end

            cand(k).E_fk = Echk;
            cand(k).eErr = norm(Echk - [Ex, Ey]);
            cand(k).assemblyMatch = (cand(k).eErr <= prm.ikFkTol);

            % Mode signs on chosen assembly
            modeK = classify_mode_2d_pantograph( ...
                q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);

            cand(k).modeValid = modeK.valid;
            cand(k).sF = modeK.sF;
            cand(k).sL = modeK.sL;
            cand(k).sR = modeK.sR;

            cand(k).sameMode = modeK.valid && ...
                (modeK.sL == modeCur.sL) && ...
                (modeK.sR == modeCur.sR);

            % Jacobian safety
            if prm.useJacobianTest
                J = pantograph_numeric_jacobian_fk(q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);
                cand(k).detJ = det(J);
                cand(k).rankJ = rank(J);
                svals = svd(J);
                cand(k).sigmaMaxJ = svals(1);
                cand(k).sigmaMinJ = svals(end);
                if cand(k).sigmaMinJ > 0
                    cand(k).condJ = cand(k).sigmaMaxJ / cand(k).sigmaMinJ;
                else
                    cand(k).condJ = Inf;
                end
                n1 = norm(J(:,1));
                n2 = norm(J(:,2));
                if n1 > 0 && n2 > 0
                    cand(k).jacColCos = dot(J(:,1), J(:,2)) / (n1*n2);
                else
                    cand(k).jacColCos = NaN;
                end
                cand(k).jacobianSafe = isfinite(cand(k).detJ) && ...
                    (abs(cand(k).detJ) >= prm.singMarginAbs) && ...
                    (abs(cand(k).jacColCos) <= prm.colCosThreshold);
            else
                cand(k).detJ = NaN;
                cand(k).rankJ = NaN;
                cand(k).sigmaMaxJ = NaN;
                cand(k).sigmaMinJ = NaN;
                cand(k).condJ = NaN;
                cand(k).jacColCos = NaN;
                cand(k).jacobianSafe = true;
            end
        else
            cand(k).E_fk = [NaN, NaN];
            cand(k).eErr = NaN;
            cand(k).assemblyMatch = false;
            cand(k).modeValid = false;
            cand(k).sF = NaN;
            cand(k).sL = NaN;
            cand(k).sR = NaN;
            cand(k).sameMode = false;
            cand(k).detJ = NaN;
            cand(k).rankJ = NaN;
            cand(k).sigmaMaxJ = NaN;
            cand(k).sigmaMinJ = NaN;
            cand(k).condJ = NaN;
            cand(k).jacColCos = NaN;
            cand(k).jacobianSafe = false;
        end

        % Joint-space distance from current q
        cand(k).distQ = norm(angle_diff_vec(q, qCurrent));

        % Priority class
        cand(k).priorityClass = assignPriorityClass(cand(k));

        % Bit code for diagnostics:
        % bit3 = inJointLimits
        % bit2 = assemblyMatch
        % bit1 = jacobianSafe
        % bit0 = sameMode
        cand(k).testCode = ...
            8 * double(cand(k).inJointLimits) + ...
            4 * double(cand(k).assemblyMatch) + ...
            2 * double(cand(k).jacobianSafe) + ...
            1 * double(cand(k).sameMode);
    end

    result.candidateTable = cand;

    % -----------------------------
    % Step 3: global diagnosis before selection
    % -----------------------------
    assemblyMask = arrayfun(@(r) r.fkValid && r.assemblyMatch, cand);
    limMask      = arrayfun(@(r) r.fkValid && r.assemblyMatch && r.inJointLimits, cand);
    safeMask     = arrayfun(@(r) r.fkValid && r.assemblyMatch && r.inJointLimits && r.jacobianSafe, cand);
    classMask    = arrayfun(@(r) r.priorityClass >= prm.minAcceptableClass, cand);

    if ~any(assemblyMask)
        result.statusCode = 30;
        result.statusText = 'IK candidates exist, but none match the chosen assembly branch.';
        return;
    end

    if ~any(limMask)
        result.statusCode = 40;
        result.statusText = 'Chosen-assembly solutions exist, but all violate joint limits.';
        return;
    end

    if ~any(safeMask)
        result.statusCode = 50;
        result.statusText = 'Chosen-assembly, in-limit solutions exist, but all are too close to singularity.';
        return;
    end

    if ~any(classMask)
        result.statusCode = 60;
        result.statusText = sprintf(['Safe solutions exist, but none satisfy minAcceptableClass = %d. ', ...
                                     'Example: class 3 exists but policy requires class 4.'], ...
                                     prm.minAcceptableClass);
        return;
    end

    % -----------------------------
    % Step 4: choose highest class, then nearest in q
    % -----------------------------
    admissibleIdx = find(classMask);
    admissibleClasses = [cand(admissibleIdx).priorityClass];
    bestClass = max(admissibleClasses);

    idxBestClass = admissibleIdx(admissibleClasses == bestClass);
    dists = [cand(idxBestClass).distQ];
    [~, iMin] = min(dists);
    selectedIdx = idxBestClass(iMin);

    result.success = true;
    result.qSelected = cand(selectedIdx).q;
    result.selectedCandidateIndex = selectedIdx;
    result.selectedClass = cand(selectedIdx).priorityClass;

    switch cand(selectedIdx).priorityClass
        case 4
            result.statusCode = 0;
            result.statusText = 'Success: selected class-4 candidate (safe, chosen assembly, in limits, same mode).';
        case 3
            result.statusCode = 1;
            result.statusText = 'Success: selected class-3 fallback (safe, chosen assembly, in limits, different mode).';
        case 2
            result.statusCode = 2;
            result.statusText = 'Success: selected class-2 fallback (near-singular, same mode).';
        case 1
            result.statusCode = 3;
            result.statusText = 'Success: selected class-1 fallback (near-singular, different mode).';
        otherwise
            result.statusCode = 999;
            result.statusText = 'Success, but unexpected selected class.';
    end
end

% ============================================================
% Helper: assign priority class
% ============================================================
