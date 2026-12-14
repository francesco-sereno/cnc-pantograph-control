function pts = finish_handwriting_path(P, ep)
%FINISH_HANDWRITING_PATH Common cleanup/scaling for handwritten Bezier paths.

    P = remove_consecutive_duplicates(P);

    if isfield(ep,'slant') && ~isempty(ep.slant) && ep.slant ~= 0
        P(:,1) = P(:,1) + ep.slant*(P(:,2) - mean(P(:,2)));
    end

    if isfield(ep,'smoothWindow') && ~isempty(ep.smoothWindow) && ep.smoothWindow > 2
        w = 2*floor(ep.smoothWindow/2) + 1;
        P = smooth_polyline_preserve_ends(P, w, 1);
    end

    minP = min(P, [], 1);
    maxP = max(P, [], 1);
    span = maxP - minP;
    scale = min(ep.width/span(1), ep.height/span(2));
    pts = (P - (minP + maxP)/2) * scale + ep.center;
    pts = remove_consecutive_duplicates(pts);
end
