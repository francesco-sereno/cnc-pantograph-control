function [pts, qPts] = make_joint_workspace_path_points(jw, prm, pathType)
%MAKE_JOINT_WORKSPACE_PATH_POINTS Build large validation paths safely in q-space.
% The generated q curve stays inside jw.qMinDeg/jw.qMaxDeg, then FK maps it to
% Cartesian points. This avoids IK-sheet jumps by construction while still
% producing challenging Cartesian trajectories over a large same-mode workspace.

n = max(200, jw.n);
qMin = deg2rad(jw.qMinDeg(:).');
qMax = deg2rad(jw.qMaxDeg(:).');
qC = deg2rad(jw.centerDeg(:).');
qAmp = deg2rad(jw.ampDeg(:).');
qAmp = min(qAmp, 0.98*min(qC-qMin, qMax-qC));

switch lower(pathType)
    case {'workspace_lissajous','joint_lissajous'}
        u = linspace(0, 2*pi, n).';
        f = jw.lissajousFreq;
        ph = jw.lissajousPhase;
        qA = qC(1) + qAmp(1)*sin(f(1)*u + ph);
        qB = qC(2) + qAmp(2)*sin(f(2)*u);
        qPts = [qA qB];
        qPts(end+1,:) = qPts(1,:);

    case {'workspace_sweep','joint_sweep'}
        rows = max(3, jw.sweepRows);
        qRows = linspace(qMin(2)+0.08*(qMax(2)-qMin(2)), qMax(2)-0.08*(qMax(2)-qMin(2)), rows);
        qPts = [];
        perRow = max(40, ceil(n/rows));
        for r = 1:rows
            if mod(r,2)==1
                qA = linspace(qMin(1)+0.08*(qMax(1)-qMin(1)), qMax(1)-0.08*(qMax(1)-qMin(1)), perRow).';
            else
                qA = linspace(qMax(1)-0.08*(qMax(1)-qMin(1)), qMin(1)+0.08*(qMax(1)-qMin(1)), perRow).';
            end
            qB = qRows(r)*ones(perRow,1);
            qPts = [qPts; qA qB]; %#ok<AGROW>
        end

    case {'workspace_perimeter','joint_perimeter'}
        r = deg2rad(jw.cornerRadiusDeg);
        qLo = qMin + 0.10*(qMax-qMin);
        qHi = qMax - 0.10*(qMax-qMin);
        rr = struct();
        rr.center = (qLo+qHi)/2;
        rr.width = qHi(1)-qLo(1);
        rr.height = qHi(2)-qLo(2);
        rr.cornerRadius = min(r, 0.25*min(rr.width, rr.height));
        rr.nPerCorner = 50;
        rr.nPerEdge = 80;
        qPts = make_rounded_rectangle_points_q(rr);

    case {'workspace_clover','joint_clover'}
        u = linspace(0, 2*pi, n).';
        rad = 0.72 + 0.23*cos(3*u);
        qA = qC(1) + qAmp(1)*rad.*cos(u);
        qB = qC(2) + qAmp(2)*rad.*sin(u);
        qPts = [qA qB];
        qPts(end+1,:) = qPts(1,:);

    otherwise
        error('Unknown joint-workspace path type: %s', pathType);
end

qPts(:,1) = min(max(qPts(:,1), qMin(1)), qMax(1));
qPts(:,2) = min(max(qPts(:,2), qMin(2)), qMax(2));
qPts = remove_consecutive_duplicates(qPts);

if isfield(jw,'smoothWindow') && jw.smoothWindow >= 5
    qPts = smooth_polyline_preserve_ends(qPts, jw.smoothWindow, 2);
end

pts = NaN(size(qPts));
for k = 1:size(qPts,1)
    pts(k,:) = pantograph_fk_branch(qPts(k,1), qPts(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
end
pts = remove_consecutive_duplicates(pts);
end

function pts = make_rounded_rectangle_points_q(rr)
    c = rr.center; w = rr.width; h = rr.height; r = rr.cornerRadius;
    r = min(r, 0.49*min(w,h));
    ne = rr.nPerEdge;
    nc = rr.nPerCorner;
    xL = c(1)-w/2; xR = c(1)+w/2; yB = c(2)-h/2; yT = c(2)+h/2;
    centers = [xR-r yT-r; xL+r yT-r; xL+r yB+r; xR-r yB+r];
    angs = {linspace(0, pi/2, nc), linspace(pi/2, pi, nc), linspace(pi, 3*pi/2, nc), linspace(3*pi/2, 2*pi, nc)};
    top    = [linspace(xR-r, xL+r, ne).', yT*ones(ne,1)];
    left   = [xL*ones(ne,1), linspace(yT-r, yB+r, ne).'];
    bottom = [linspace(xL+r, xR-r, ne).', yB*ones(ne,1)];
    right  = [xR*ones(ne,1), linspace(yB+r, yT-r, ne).'];
    arc1 = centers(1,:) + r*[cos(angs{1}(:)), sin(angs{1}(:))];
    arc2 = centers(2,:) + r*[cos(angs{2}(:)), sin(angs{2}(:))];
    arc3 = centers(3,:) + r*[cos(angs{3}(:)), sin(angs{3}(:))];
    arc4 = centers(4,:) + r*[cos(angs{4}(:)), sin(angs{4}(:))];
    pts = [arc1; top; arc2; left; arc3; bottom; arc4; right];
    pts = remove_consecutive_duplicates(pts);
    pts(end+1,:) = pts(1,:);
end
