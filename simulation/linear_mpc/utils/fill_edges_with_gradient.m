function y = fill_edges_with_gradient(y, xForGrad, Ts, half)
    yg = gradient(xForGrad, Ts);
    n = numel(y);
    edge = min(half, floor(n/2));
    if edge > 0
        y(1:edge) = yg(1:edge);
        y(n-edge+1:n) = yg(n-edge+1:n);
    end
end


