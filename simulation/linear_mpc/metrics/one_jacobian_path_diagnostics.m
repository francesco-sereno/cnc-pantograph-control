function jac = one_jacobian_path_diagnostics(qPath, prm)
    N = size(qPath,1);
    jac.detJ = NaN(N,1);
    jac.sigmaMin = NaN(N,1);
    jac.sigmaMax = NaN(N,1);
    jac.condJ = NaN(N,1);
    jac.cosCols = NaN(N,1);
    for k = 1:N
        J = pantograph_numeric_jacobian_fk(qPath(k,1), qPath(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
        if any(~isfinite(J),'all')
            continue;
        end
        svals = svd(J);
        jac.detJ(k) = det(J);
        jac.sigmaMin(k) = min(svals);
        jac.sigmaMax(k) = max(svals);
        if jac.sigmaMin(k) > 0
            jac.condJ(k) = jac.sigmaMax(k)/jac.sigmaMin(k);
        end
        c1 = J(:,1); c2 = J(:,2);
        den = norm(c1)*norm(c2);
        if den > 0
            jac.cosCols(k) = dot(c1,c2)/den;
        end
    end
end


