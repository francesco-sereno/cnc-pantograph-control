function cloud = pantograph_workspace_cloud(cfg)
%PANTOGRAPH_WORKSPACE_CLOUD Sample the same-mode safe workspace cloud.
% The cloud is built from a rectangular joint-space sampling region, then FK maps
% admissible points to Cartesian workspace. This is only for plotting/path-design
% diagnostics, not for realtime control.

prm = cfg.prm;
wc = cfg.workspaceCloud;

if isfield(wc,'useMpcJointBox') && wc.useMpcJointBox && isfield(cfg,'mpc') && isfield(cfg.mpc,'qMin') && isfield(cfg.mpc,'qMax')
    qMin = cfg.mpc.qMin(:).';
    qMax = cfg.mpc.qMax(:).';
else
    qMin = deg2rad([prm.thetaA_lim_deg(1), prm.thetaB_lim_deg(1)]);
    qMax = deg2rad([prm.thetaA_lim_deg(2), prm.thetaB_lim_deg(2)]);
end

n = wc.gridN;
qA = linspace(qMin(1), qMax(1), n);
qB = linspace(qMin(2), qMax(2), n);

homeMode = classify_mode_2d_pantograph(cfg.qHome(1), cfg.qHome(2), prm.Lb, prm.Bx, prm.assemblyChoice);
if ~homeMode.valid
    homeSigns = [NaN NaN];
else
    homeSigns = [homeMode.sL, homeMode.sR];
end

E = NaN(n*n,2);
Q = NaN(n*n,2);
valid = false(n*n,1);
safe = false(n*n,1);
modeOK = false(n*n,1);
sigmaMin = NaN(n*n,1);
condJ = NaN(n*n,1);
cosCols = NaN(n*n,1);
modeSigns = NaN(n*n,2);

idx = 0;
for i = 1:n
    for j = 1:n
        idx = idx + 1;
        q = [qA(j), qB(i)];
        Q(idx,:) = q;

        mode = classify_mode_2d_pantograph(q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);
        if ~mode.valid
            continue;
        end

        E(idx,:) = mode.E;
        valid(idx) = true;
        modeSigns(idx,:) = [mode.sL, mode.sR];

        if ~wc.sameModeOnly || all(modeSigns(idx,:) == homeSigns)
            modeOK(idx) = true;
        end

        J = pantograph_numeric_jacobian_fk(q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);
        if all(isfinite(J(:)))
            sv = svd(J);
            sigmaMin(idx) = sv(end);
            condJ(idx) = sv(1)/max(sv(end), 1e-14);
            denom = norm(J(:,1))*norm(J(:,2));
            if denom > 0
                cosCols(idx) = dot(J(:,1), J(:,2))/denom;
            end
        end

        isJacSafe = isfinite(sigmaMin(idx)) && isfinite(condJ(idx));
        if isJacSafe
            if isfield(cfg,'bgSigmaMinThresh')
                isJacSafe = isJacSafe && sigmaMin(idx) >= cfg.bgSigmaMinThresh;
            end
            if isfield(cfg,'bgCondThresh')
                isJacSafe = isJacSafe && condJ(idx) <= cfg.bgCondThresh;
            end
            if isfield(prm,'colCosThreshold') && isfinite(cosCols(idx))
                isJacSafe = isJacSafe && abs(cosCols(idx)) <= prm.colCosThreshold;
            end
        end
        safe(idx) = isJacSafe;
    end
end

if wc.jacobianSafeOnly
    keep = valid & modeOK & safe;
else
    keep = valid & modeOK;
end

cloud = struct();
cloud.E = E(keep,:);
cloud.q = Q(keep,:);
cloud.valid = valid;
cloud.safe = safe;
cloud.modeOK = modeOK;
cloud.keep = keep;
cloud.qMin = qMin;
cloud.qMax = qMax;
cloud.homeSigns = homeSigns;
cloud.modeSigns = modeSigns(keep,:);
cloud.sigmaMin = sigmaMin(keep);
cloud.condJ = condJ(keep);
cloud.cosCols = cosCols(keep);
cloud.gridN = n;
cloud.description = 'same-mode workspace cloud from sampled joint-space box';

% Downsample for plotting only.
if isfield(wc,'maxPlotPoints') && size(cloud.E,1) > wc.maxPlotPoints
    sel = round(linspace(1, size(cloud.E,1), wc.maxPlotPoints));
    cloud.Eplot = cloud.E(sel,:);
    cloud.qPlot = cloud.q(sel,:);
else
    cloud.Eplot = cloud.E;
    cloud.qPlot = cloud.q;
end
end
