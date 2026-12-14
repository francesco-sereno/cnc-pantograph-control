function Pout = smooth_polyline_preserve_ends(P, window, passes)
    if nargin < 3, passes = 1; end
    window = max(3, window);
    if mod(window,2) == 0, window = window + 1; end
    Pout = P;
    if size(P,1) < window
        return;
    end
    for k = 1:passes
        Px = movmean(Pout(:,1), window, 'Endpoints','shrink');
        Py = movmean(Pout(:,2), window, 'Endpoints','shrink');
        Pout = [Px Py];
        Pout(1,:) = P(1,:);
        Pout(end,:) = P(end,:);
    end
end



