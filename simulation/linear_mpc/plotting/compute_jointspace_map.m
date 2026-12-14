function jsMap = compute_jointspace_map(prm, gridN, sigmaMinThresh, condThresh)
    thA_deg = linspace(prm.thetaA_lim_deg(1), prm.thetaA_lim_deg(2), gridN);
    thB_deg = linspace(prm.thetaB_lim_deg(1), prm.thetaB_lim_deg(2), gridN);
    thA = deg2rad(thA_deg);
    thB = deg2rad(thB_deg);

    nA = numel(thA);
    nB = numel(thB);

    valid = false(nB, nA);
    Jvalid = false(nB, nA);
    detJ = NaN(nB, nA);
    sigmaMin = NaN(nB, nA);
    condJ = NaN(nB, nA);

    for i = 1:nB
        for j = 1:nA
            [g, ok] = fk_2d_pantograph(thA(j), thB(i), prm.Lb, prm.Bx);
            if ~ok, continue; end

            switch lower(prm.assemblyChoice)
                case 'upper'
                    E = g.E_upper;
                case 'lower'
                    E = g.E_lower;
                otherwise
                    error('assemblyChoice must be upper or lower.');
            end

            if all(isfinite(E))
                valid(i,j) = true;
            end

            J = pantograph_numeric_jacobian_fk(thA(j), thB(i), prm.Lb, prm.Bx, prm.assemblyChoice);
            if all(isfinite(J(:)))
                sv = svd(J);
                detJ(i,j) = det(J);
                sigmaMin(i,j) = sv(2);
                condJ(i,j) = sv(1)/max(sv(2), 1e-14);
                Jvalid(i,j) = true;
            end
        end
    end

    nearSing = Jvalid & (sigmaMin < sigmaMinThresh | condJ > condThresh);

    jsMap = struct();
    jsMap.thA_deg = thA_deg;
    jsMap.thB_deg = thB_deg;
    jsMap.valid = valid;
    jsMap.Jvalid = Jvalid;
    jsMap.detJ = detJ;
    jsMap.sigmaMin = sigmaMin;
    jsMap.condJ = condJ;
    jsMap.nearSing = nearSing;
    jsMap.sigmaMinThresh = sigmaMinThresh;
    jsMap.condThresh = condThresh;
end


