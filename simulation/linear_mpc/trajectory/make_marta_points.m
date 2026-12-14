function pts = make_marta_points(mp)
    % MAKE_MARTA_POINTS
    % Produces a continuous single-stroke-ish path that writes "MARTA".
    % Units below are normalized letter coordinates. The final path is scaled,
    % centered, rounded, and sampled approximately by arclength.
    %
    % The path includes deliberate connector strokes between letter features.
    % For a physical CNC/plotter this means the tool would not lift. If you later
    % add pen-up/tool-up support, replace the connector segments by NaN breaks and
    % handle each stroke separately.

    H = 1.0;
    gap = 0.22;
    Wm = 0.85; Wa = 0.70; Wr = 0.70; Wt = 0.70;
    x = 0.0;

    P = [];

    % M: bottom-left -> top-left -> middle valley -> top-right -> bottom-right
    M = [x,0; x,H; x+0.22,H; x+0.43,0.45; x+0.64,H; x+Wm,H; x+Wm,0];
    P = [P; M]; %#ok<AGROW>
    x = x + Wm + gap;

    % Connector to A bottom-left
    P = [P; x,0]; %#ok<AGROW>

    % A: bottom-left -> top -> bottom-right -> mid-right -> mid-left -> connector to next
    A = [x,0; x+Wa/2,H; x+Wa,0; x+0.55*Wa,0.48; x+0.27*Wa,0.48; x+Wa,0];
    P = [P; A(2:end,:)]; %#ok<AGROW>
    x = x + Wa + gap;

    % R: bottom-left -> top-left -> top-right -> bowl -> mid-left -> diagonal leg
    P = [P; x,0]; %#ok<AGROW>
    R = [x,0; x,H; x+0.52*Wr,H; x+Wr,0.78; x+0.52*Wr,0.55; x,0.55; x+Wr,0];
    P = [P; R(2:end,:)]; %#ok<AGROW>
    x = x + Wr + gap;

    % T: from previous bottom to top-left of bar, top bar, center down
    P = [P; x,0; x, H]; %#ok<AGROW>
    T = [x,H; x+Wt,H; x+Wt/2,H; x+Wt/2,0];
    P = [P; T(2:end,:)]; %#ok<AGROW>
    x = x + Wt + gap;

    % A again
    P = [P; x,0]; %#ok<AGROW>
    A2 = [x,0; x+Wa/2,H; x+Wa,0; x+0.55*Wa,0.48; x+0.27*Wa,0.48; x+Wa,0];
    P = [P; A2(2:end,:)]; %#ok<AGROW>

    % Densify normalized polyline before smoothing/rounding.
    P = remove_consecutive_duplicates(P);
    P = densify_polyline_points(P, max(4, mp.nPerSegment));

    % Light low-pass geometric smoothing to avoid perfectly sharp corners.
    % This preserves endpoints and is intentionally mild so the letters remain readable.
    P = smooth_polyline_preserve_ends(P, 9, 2);

    % Scale and center into workspace.
    minP = min(P, [], 1);
    maxP = max(P, [], 1);
    span = maxP - minP;
    scale = min(mp.width/span(1), mp.height/span(2));
    pts = (P - (minP+maxP)/2) * scale + mp.center;

    % Optional corner rounding after metric scaling. This is conservative:
    % it smooths short kinks, but does not try to maintain exact stroke corners.
    if isfield(mp,'cornerRadius') && mp.cornerRadius > 0
        % Convert requested radius into an approximate smoothing window.
        ds = mean(vecnorm(diff(pts),2,2), 'omitnan');
        if isfinite(ds) && ds > 0
            w = max(5, 2*floor(mp.cornerRadius/ds)+1);
            w = min(w, 31);
            pts = smooth_polyline_preserve_ends(pts, w, 2);
        end
    end

    pts = remove_consecutive_duplicates(pts);
end



