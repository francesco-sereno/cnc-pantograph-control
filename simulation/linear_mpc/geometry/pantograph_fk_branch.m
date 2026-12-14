function E = pantograph_fk_branch(thetaA, thetaB, Lb, Bx, assemblyChoice)
    [g, ok] = fk_2d_pantograph(thetaA, thetaB, Lb, Bx);
    if ~ok
        E = [NaN, NaN];
        return;
    end

    switch lower(assemblyChoice)
        case 'upper'
            E = g.E_upper;
        case 'lower'
            E = g.E_lower;
        otherwise
            error('assemblyChoice must be ''upper'' or ''lower''.');
    end
end

% ============================================================
% Helper: wrapped angle difference vector
% ============================================================
