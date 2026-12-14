function pts = make_rounded_rectangle_points(rr)
    c = rr.center; w = rr.width; h = rr.height; r = rr.cornerRadius;
    r = min(r, 0.49*min(w,h));
    ne = max(2, rr.nPerEdge);
    nc = max(5, rr.nPerCorner);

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

    % Counterclockwise path, starting near top-right corner.
    pts = [arc1; top; arc2; left; arc3; bottom; arc4; right];
    pts = remove_consecutive_duplicates(pts);
    pts(end+1,:) = pts(1,:);
end



