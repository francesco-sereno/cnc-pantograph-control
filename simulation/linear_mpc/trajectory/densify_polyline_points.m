function Pout = densify_polyline_points(P, nPerSegment)
    Pout = [];
    for i = 1:size(P,1)-1
        p0 = P(i,:);
        p1 = P(i+1,:);
        segLen = norm(p1-p0);
        n = max(2, ceil(nPerSegment * segLen / 0.25));
        a = linspace(0,1,n).';
        seg = p0 + a.*(p1-p0);
        if i > 1
            seg = seg(2:end,:);
        end
        Pout = [Pout; seg]; %#ok<AGROW>
    end
end



