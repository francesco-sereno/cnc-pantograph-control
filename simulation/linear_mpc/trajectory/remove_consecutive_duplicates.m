function pts = remove_consecutive_duplicates(pts)
    keep = [true; vecnorm(diff(pts),2,2) > 1e-12];
    pts = pts(keep,:);
end


