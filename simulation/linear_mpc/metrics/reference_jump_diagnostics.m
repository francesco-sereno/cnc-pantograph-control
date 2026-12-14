function jumpDiag = reference_jump_diagnostics(t, qDes, Edes)
    dq = diff(qDes,1,1);
    dE = diff(Edes,1,1);
    jumpDiag.dqStepNorm = vecnorm(dq,2,2);
    jumpDiag.dEStepNorm = vecnorm(dE,2,2);
    jumpDiag.medianNormJump = median(jumpDiag.dqStepNorm,'omitnan');
    [jumpDiag.maxNormJump, imax] = max(jumpDiag.dqStepNorm,[],'omitnan');
    if isempty(imax) || isnan(imax)
        jumpDiag.maxJumpTime = NaN;
    else
        jumpDiag.maxJumpTime = t(imax+1);
    end
    if jumpDiag.medianNormJump > 0
        jumpDiag.maxToMedianRatio = jumpDiag.maxNormJump / jumpDiag.medianNormJump;
    else
        jumpDiag.maxToMedianRatio = Inf;
    end
end


