function dmin = point_to_polyline_distance(P, poly)
    % Geometric contour error: distance from each actual point P(k,:) to the
    % nearest segment of the desired geometric path poly.
    P = P(:,1:2);
    poly = poly(:,1:2);
    segA = poly(1:end-1,:);
    segB = poly(2:end,:);
    dmin = inf(size(P,1),1);
    for i = 1:size(segA,1)
        A = segA(i,:); B = segB(i,:);
        AB = B - A;
        denom = dot(AB, AB);
        if denom < 1e-14
            proj = A;
            d = vecnorm(P - proj, 2, 2);
        else
            alpha = ((P - A)*AB.')/denom;
            alpha = max(0, min(1, alpha));
            proj = A + alpha.*AB;
            d = vecnorm(P - proj, 2, 2);
        end
        dmin = min(dmin, d);
    end
end


