function dE = pantograph_safe_diff(thetaA, thetaB, Lb, Bx, assemblyChoice, E0, eps, var)
% Try forward, backward, then central difference, falling back gracefully.

    switch var
        case 'A'
            Ef = pantograph_fk_branch(thetaA + eps,  thetaB, Lb, Bx, assemblyChoice);
            Eb = pantograph_fk_branch(thetaA - eps,  thetaB, Lb, Bx, assemblyChoice);
        case 'B'
            Ef = pantograph_fk_branch(thetaA, thetaB + eps,  Lb, Bx, assemblyChoice);
            Eb = pantograph_fk_branch(thetaA, thetaB - eps,  Lb, Bx, assemblyChoice);
    end

    fwd_ok = all(isfinite(Ef));
    bwd_ok = all(isfinite(Eb));

    if fwd_ok && bwd_ok
        % Central difference — most accurate, use when both sides are valid
        dE = (Ef - Eb) / (2*eps);
    elseif fwd_ok
        % Only forward is feasible — one-sided
        dE = (Ef - E0) / eps;
    elseif bwd_ok
        % Only backward is feasible — one-sided
        dE = (E0 - Eb) / eps;
    else
        % Both perturbed configs are infeasible: we're cornered in the workspace.
        % Return zeros — the Jacobian column is indeterminate, treat as singular.
        warning('numeric_jacobian_fk:infeasiblePerturbation', ...
            'Both ±ε perturbations of %s are infeasible at (%.4f, %.4f). Jacobian column set to zero.', ...
            var, thetaA, thetaB);
        dE = zeros(size(E0));
    end
end

% ============================================================
% Helper: chosen FK branch
% ============================================================
