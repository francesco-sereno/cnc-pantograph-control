function E = eval_polyline_by_arclength(pts, s, closed)
    if closed && norm(pts(end,:) - pts(1,:)) > 1e-12
        pts = [pts; pts(1,:)];
    end
    d = vecnorm(diff(pts),2,2);
    L = sum(d);
    if L <= 0
        error('Polyline length is zero.');
    end
    cum = [0; cumsum(d)]/L;

    if closed
        ss = mod(s, 1);
        ss(abs(ss) < 1e-14 & s > 0) = 1; % keep exact endpoint looking closed
    else
        ss = max(0, min(s, 1));
    end

    E = NaN(numel(s),2);
    for k = 1:numel(s)
        sk = ss(k);
        idx = find(cum <= sk, 1, 'last');
        if idx >= numel(cum)
            idx = numel(cum)-1;
        end
        denom = cum(idx+1)-cum(idx);
        if denom < 1e-14
            a = 0;
        else
            a = (sk-cum(idx))/denom;
        end
        E(k,:) = (1-a)*pts(idx,:) + a*pts(idx+1,:);
    end
end



