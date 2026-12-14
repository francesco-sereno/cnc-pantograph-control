function [s, info] = make_path_aware_timing_law(t, T_total, timing, path, prm, qHome, qdMax)
%MAKE_PATH_AWARE_TIMING_LAW Generic path-dependent progress laws s(t).
%
% These laws keep the user-facing total duration T_total fixed.  They do not
% directly prescribe x(t), y(t), q(t).  Instead they build a nonuniform mapping
% from a smooth normalized time variable sigma(t) to normalized arclength s.
%
% Supported timing.type values:
%   'curvature_slowdown' / 'curvature' / 'path_curvature'
%       Slows down where the Cartesian path has large curvature.
%   'jointvel_slowdown' / 'joint_velocity_slowdown' / 'joint_velocity'
%       Slows down where small Cartesian arclength changes require large joint
%       motion, estimated from IK on a dense path grid.
%
% The endpoint behavior is deliberately composed with a minimum-jerk sigma(t),
% so ds/dt is zero at the beginning and end of the whole path even though the
% internal speed-shaping profile is path-dependent.

if nargin < 7 || isempty(qdMax)
    qdMax = [Inf; Inf];
end

M = getfield_default(timing, 'pathGridN', 2000);
M = max(101, round(M));
u = linspace(0, 1, M).';

% Base time progress.  This is the key continuity safeguard: even when the
% spatial speed profile is nonuniform, sigma_dot(0)=sigma_dot(T)=0.
tau = max(0, min(t(:) / T_total, 1));
sigma = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;

switch lower(timing.type)
    case {'curvature_slowdown','curvature','path_curvature'}
        [Egrid, ~] = evaluate_path(path, u, prm);
        vShape = curvature_speed_shape(u, Egrid, timing);
        lawName = 'curvature_slowdown';

    case {'jointvel_slowdown','joint_velocity_slowdown','joint_velocity','joint_velocity_limit','jointvel_limit'}
        [Egrid, ~] = evaluate_path(path, u, prm);
        [vShape, jointInfo] = joint_velocity_speed_shape(u, Egrid, timing, prm, qHome, qdMax);
        lawName = 'jointvel_slowdown';

    otherwise
        error('Unknown path-aware timing.type: %s', timing.type);
end

% Difficulty coordinate: regions with low allowed speed consume more normalized
% time.  Inverting this coordinate gives s = h(sigma).
difficulty = 1 ./ max(vShape(:), 1e-9);
c = cumtrapz(u, difficulty);
if c(end) <= 0 || ~isfinite(c(end))
    error('Path-aware timing failed: invalid cumulative difficulty.');
end
c = c / c(end);

% Remove duplicate c samples caused by numerical flat spots before interp1.
[cUnique, ia] = unique(c, 'stable');
uUnique = u(ia);
if cUnique(1) > 0
    cUnique = [0; cUnique]; %#ok<AGROW>
    uUnique = [0; uUnique]; %#ok<AGROW>
end
if cUnique(end) < 1
    cUnique = [cUnique; 1]; %#ok<AGROW>
    uUnique = [uUnique; 1]; %#ok<AGROW>
end

s01 = interp1(cUnique, uUnique, sigma, 'pchip', 'extrap');
s01 = max(0, min(s01, 1));
cycles = getfield_default(timing, 'cycles', 1.0);
s = cycles * s01;

info = struct();
info.type = lawName;
info.uGrid = u;
info.vShape = vShape(:);
info.difficulty = difficulty(:);
info.cDifficulty = c(:);
info.T_total = T_total;
info.cycles = cycles;
info.meanSpeedShape = mean(vShape(:), 'omitnan');
info.minSpeedShape = min(vShape(:), [], 'omitnan');
info.maxSpeedShape = max(vShape(:), [], 'omitnan');
if exist('jointInfo','var')
    info.jointInfo = jointInfo;
end
end

function vShape = curvature_speed_shape(u, Egrid, timing)
% Compute curvature kappa(s) from sampled Cartesian path.
dx  = gradient(Egrid(:,1), u);
dy  = gradient(Egrid(:,2), u);
ddx = gradient(dx, u);
ddy = gradient(dy, u);
spd2 = dx.^2 + dy.^2;
kappa = abs(dx.*ddy - dy.*ddx) ./ max(spd2.^(3/2), 1e-12);
kappa(~isfinite(kappa)) = 0;

k95 = robust_percentile(kappa, 95);
if k95 <= 1e-12
    kNorm = zeros(size(kappa));
else
    kNorm = min(kappa / k95, 5.0);
end

gain = getfield_default(timing, 'curvatureGain', 3.0);
minFrac = getfield_default(timing, 'minSpeedFrac', 0.18);
vShape = 1 ./ (1 + gain*kNorm);
vShape = max(minFrac, vShape);

% Optional smoothing prevents tiny point/noise artifacts from making the timing
% law chattery.
win = getfield_default(timing, 'speedSmoothWindow', 41);
vShape = smooth_vector_local(vShape, win);
vShape = max(minFrac, vShape);
vShape = vShape / max(vShape);
end

function [vShape, jointInfo] = joint_velocity_speed_shape(u, Egrid, timing, prm, qHome, qdMax)
% Estimate q(u) by IK, then slow down where |dq/du| is large.
M = numel(u);
qGrid = NaN(M,2);
statusCode = NaN(M,1);

res0 = ik_select_mode_aware_advanced(Egrid(1,1), Egrid(1,2), qHome, prm);
if ~res0.success
    error('jointvel_slowdown timing failed: initial dense-grid IK failed: %s', res0.statusText);
end
qPrev = res0.qSelected;
for k = 1:M
    res = ik_select_mode_aware_advanced(Egrid(k,1), Egrid(k,2), qPrev, prm);
    statusCode(k) = res.statusCode;
    if ~res.success
        error('jointvel_slowdown timing failed at dense grid k=%d/%d: %s', k, M, res.statusText);
    end
    qGrid(k,:) = res.qSelected;
    qPrev = qGrid(k,:);
end
qGrid = unwrap(qGrid, [], 1);

dqdu = zeros(M,2);
for j = 1:2
    dqdu(:,j) = gradient(qGrid(:,j), u);
end

qdMax = qdMax(:).';
qdMax(~isfinite(qdMax) | qdMax <= 0) = Inf;
allowA = qdMax(1) ./ max(abs(dqdu(:,1)), 1e-9);
allowB = qdMax(2) ./ max(abs(dqdu(:,2)), 1e-9);
vAllow = min(allowA, allowB);
vAllow(~isfinite(vAllow)) = max(vAllow(isfinite(vAllow)), [], 'omitnan');
if isempty(vAllow) || all(~isfinite(vAllow))
    vAllow = ones(M,1);
end

% Normalize to a shape.  This is a redistribution law under fixed total time,
% not a strict TOPP/velocity-limit solver.
vShape = vAllow / max(vAllow, [], 'omitnan');
minFrac = getfield_default(timing, 'jointMinSpeedFrac', getfield_default(timing, 'minSpeedFrac', 0.15));
vShape = max(minFrac, vShape);
win = getfield_default(timing, 'speedSmoothWindow', 41);
vShape = smooth_vector_local(vShape, win);
vShape = max(minFrac, vShape);
vShape = vShape / max(vShape);

jointInfo = struct();
jointInfo.qGrid = qGrid;
jointInfo.dqdu = dqdu;
jointInfo.vAllowRaw = vAllow;
jointInfo.statusCode = statusCode;
jointInfo.qdMaxUsed = qdMax;
end

function y = smooth_vector_local(x, win)
win = round(win);
if win <= 1 || numel(x) < 3
    y = x;
    return;
end
if mod(win,2)==0
    win = win + 1;
end
win = min(win, numel(x));
if mod(win,2)==0
    win = win - 1;
end
if win < 3
    y = x;
    return;
end
ker = ones(win,1)/win;
pad = floor(win/2);
xpad = [repmat(x(1),pad,1); x(:); repmat(x(end),pad,1)];
y = conv(xpad, ker, 'valid');
end

function p = robust_percentile(x, pct)
x = x(:);
x = x(isfinite(x));
if isempty(x)
    p = NaN;
    return;
end
x = sort(x);
idx = 1 + (numel(x)-1)*pct/100;
lo = floor(idx); hi = ceil(idx);
if lo == hi
    p = x(lo);
else
    a = idx-lo;
    p = (1-a)*x(lo) + a*x(hi);
end
end

function val = getfield_default(s, name, defaultVal)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
    val = s.(name);
else
    val = defaultVal;
end
end
