function pts = make_seko_points(ep)
%MAKE_SEKO_POINTS Smooth single-stroke cursive path spelling "seko".
%   Continuous pen-down path based on the user's purple handwriting sample.
%   The k is drawn as one stroke: tall stem, then a diagonal arm and leg with
%   connector strokes, so the path can be executed by the same pipeline.

    if ~isfield(ep,'nPerBezier') || isempty(ep.nPerBezier), ep.nPerBezier = 40; end
    if ~isfield(ep,'smoothWindow') || isempty(ep.smoothWindow), ep.smoothWindow = 5; end
    if ~isfield(ep,'slant') || isempty(ep.slant), ep.slant = 0.02; end

    n = max(10, round(ep.nPerBezier));
    P = [];

    % s: low entry, small upper loop, wide lower sweep.
    P = addB(P, [-0.25 0.24], [0.05 0.10], [0.46 0.10], [0.58 0.36], n);
    P = addB(P, [0.58 0.36], [0.70 0.64], [0.35 0.78], [0.20 0.62], n);
    P = addB(P, [0.20 0.62], [0.06 0.44], [0.42 0.36], [0.62 0.24], n);
    P = addB(P, [0.62 0.24], [0.92 0.05], [0.40 -0.08], [0.08 0.02], n);
    P = addB(P, [0.08 0.02], [0.48 0.07], [0.90 0.18], [1.16 0.35], n);

    % e: large loop in the same baseline style.
    P = addB(P, [1.16 0.35], [1.30 0.72], [1.72 0.98], [1.98 0.76], n);
    P = addB(P, [1.98 0.76], [2.22 0.54], [1.98 0.16], [1.58 0.22], n);
    P = addB(P, [1.58 0.22], [1.24 0.30], [1.36 0.68], [1.72 0.62], n);
    P = addB(P, [1.72 0.62], [2.15 0.56], [2.30 0.26], [2.62 0.36], n);

    % k: up the tall stem, down again, diagonal upper arm, then lower leg.
    P = addB(P, [2.62 0.36], [2.86 0.66], [3.00 1.10], [3.08 1.42], n);
    P = addB(P, [3.08 1.42], [3.12 1.04], [3.10 0.44], [3.08 0.02], n);
    P = addB(P, [3.08 0.02], [3.18 0.34], [3.42 0.55], [3.78 0.92], n);
    P = addB(P, [3.78 0.92], [3.55 0.70], [3.36 0.54], [3.20 0.40], n);
    P = addB(P, [3.20 0.40], [3.46 0.22], [3.72 0.08], [4.05 0.12], n);

    % o: round loop and final exit.
    P = addB(P, [4.05 0.12], [4.28 0.22], [4.38 0.70], [4.66 0.82], n);
    P = addB(P, [4.66 0.82], [5.08 1.00], [5.42 0.60], [5.32 0.30], n);
    P = addB(P, [5.32 0.30], [5.18 -0.04], [4.60 -0.04], [4.48 0.34], n);
    P = addB(P, [4.48 0.34], [4.38 0.70], [4.90 0.90], [5.30 0.56], n);
    P = addB(P, [5.30 0.56], [5.54 0.38], [5.60 0.18], [5.92 0.24], n);

    pts = finish_handwriting_path(P, ep);
end

function P = addB(P, p0, p1, p2, p3, n)
    t = linspace(0,1,n).';
    B = (1-t).^3.*p0 + 3*(1-t).^2.*t.*p1 + 3*(1-t).*t.^2.*p2 + t.^3.*p3;
    if ~isempty(P), B = B(2:end,:); end
    P = [P; B]; %#ok<AGROW>
end
