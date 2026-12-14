function dLocal = local_point_to_path_distance(P, pathSamples, windowSamples)
    P = P(:,1:2);
    pathSamples = pathSamples(:,1:2);
    N = size(P,1);
    dLocal = NaN(N,1);
    w = max(1, round(windowSamples));
    for k = 1:N
        i0 = max(1, k-w);
        i1 = min(N, k+w);
        poly = pathSamples(i0:i1,:);
        if size(poly,1) < 2
            dLocal(k) = norm(P(k,:) - pathSamples(k,:));
        else
            dLocal(k) = point_to_polyline_distance(P(k,:), poly);
        end
    end
end




