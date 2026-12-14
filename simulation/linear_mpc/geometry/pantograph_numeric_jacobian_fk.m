function J = pantograph_numeric_jacobian_fk(thetaA, thetaB, Lb, Bx, assemblyChoice)
    epsVal = 1e-7;

    E0 = pantograph_fk_branch(thetaA, thetaB, Lb, Bx, assemblyChoice);

    % --- Column 1: dE/dthetaA ---
    dE_dA = pantograph_safe_diff(thetaA, thetaB, Lb, Bx, assemblyChoice, E0, epsVal, 'A');

    % --- Column 2: dE/dthetaB ---
    dE_dB = pantograph_safe_diff(thetaA, thetaB, Lb, Bx, assemblyChoice, E0, epsVal, 'B');

    J = [dE_dA(:), dE_dB(:)];
end


