function pts = make_emre_points(ep)
%MAKE_EMRE_POINTS Smooth single-stroke cursive path spelling "emre".
%   This version fixes the two e's.  They are not generic sinusoidal humps:
%   each e is built as a real cursive loop with an inner crossing and an exit
%   stroke.  The path remains one continuous pen-down polyline for the CNC
%   playback/IK pipeline.

    if ~isfield(ep,'nPerBezier') || isempty(ep.nPerBezier), ep.nPerBezier = 42; end
    if ~isfield(ep,'smoothWindow') || isempty(ep.smoothWindow), ep.smoothWindow = 3; end
    if ~isfield(ep,'slant') || isempty(ep.slant), ep.slant = 0.02; end

    n = max(10, round(ep.nPerBezier));
    P = [];

    % Normalized handwriting coordinates.
    % Baseline is roughly y=0.20, x-height about y=1.0.
    % The word is deliberately wide and low, matching the user's sample better
    % than the previous cramped/pointy version.

    % ------------------------------------------------------------------
    % First e: proper looped cursive e.
    % Entry -> top-left loop -> inner crossing -> exit into m.
    % ------------------------------------------------------------------
    P = addB(P, [-0.20 0.24], [ 0.04 0.25], [ 0.22 0.34], [ 0.42 0.55], n);
    P = addB(P, [ 0.42 0.55], [ 0.68 0.82], [ 0.78 1.04], [ 0.56 1.08], n);
    P = addB(P, [ 0.56 1.08], [ 0.26 1.12], [ 0.03 0.88], [ 0.00 0.58], n);
    P = addB(P, [ 0.00 0.58], [-0.03 0.28], [ 0.25 0.16], [ 0.56 0.28], n);
    P = addB(P, [ 0.56 0.28], [ 0.88 0.40], [ 0.88 0.62], [ 0.52 0.56], n); % visible e crossing
    P = addB(P, [ 0.52 0.56], [ 0.78 0.54], [ 1.02 0.46], [ 1.18 0.31], n);

    % ------------------------------------------------------------------
    % m: two rounded humps; bottom valleys are not sharp vertical spikes.
    % ------------------------------------------------------------------
    P = addB(P, [1.18 0.31], [1.32 0.42], [1.38 0.92], [1.60 1.02], n);
    P = addB(P, [1.60 1.02], [1.86 1.08], [1.78 0.34], [1.82 0.25], n);
    P = addB(P, [1.82 0.25], [1.94 0.60], [2.08 1.02], [2.34 1.02], n);
    P = addB(P, [2.34 1.02], [2.62 1.02], [2.50 0.30], [2.58 0.23], n);
    P = addB(P, [2.58 0.23], [2.84 0.22], [3.02 0.42], [3.16 0.70], n);

    % ------------------------------------------------------------------
    % r: vertical rise, small shoulder, and smooth connection to final e.
    % ------------------------------------------------------------------
    P = addB(P, [3.16 0.70], [3.30 1.00], [3.30 1.24], [3.44 1.24], n);
    P = addB(P, [3.44 1.24], [3.56 1.22], [3.46 0.36], [3.52 0.25], n);
    P = addB(P, [3.52 0.25], [3.70 0.58], [4.00 0.96], [4.30 0.73], n);
    P = addB(P, [4.30 0.73], [4.18 0.55], [4.00 0.45], [3.86 0.42], n);
    P = addB(P, [3.86 0.42], [4.05 0.36], [4.24 0.34], [4.46 0.43], n);

    % ------------------------------------------------------------------
    % Final e: same construction as first e, but stretched slightly flatter
    % with a rightward finishing flourish.
    % ------------------------------------------------------------------
    P = addB(P, [4.46 0.43], [4.66 0.56], [4.84 0.82], [5.10 0.96], n);
    P = addB(P, [5.10 0.96], [5.42 1.12], [5.72 0.96], [5.66 0.72], n);
    P = addB(P, [5.66 0.72], [5.60 0.44], [5.26 0.30], [4.98 0.38], n);
    P = addB(P, [4.98 0.38], [4.78 0.45], [4.92 0.72], [5.25 0.66], n); % visible e crossing
    P = addB(P, [5.25 0.66], [5.62 0.60], [5.82 0.34], [6.20 0.34], n);

    pts = finish_handwriting_path(P, ep);
end

function P = addB(P, p0, p1, p2, p3, n)
    t = linspace(0,1,n).';
    B = (1-t).^3.*p0 + 3*(1-t).^2.*t.*p1 + 3*(1-t).*t.^2.*p2 + t.^3.*p3;
    if ~isempty(P), B = B(2:end,:); end
    P = [P; B]; %#ok<AGROW>
end
