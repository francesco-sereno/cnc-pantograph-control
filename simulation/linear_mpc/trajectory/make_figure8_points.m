function pts = make_figure8_points(f8)
    n = 500;
    u = linspace(0, 2*pi, n).';
    x = (f8.width/2) * sin(u);
    y = (f8.height/2) * sin(u).*cos(u);
    pts = f8.center + [x y];
    pts(end+1,:) = pts(1,:);
end



