function pts = make_sine_ribbon_points(sr)
    n = 500;
    x = linspace(sr.x0, sr.x1, n).';
    u = linspace(0, 1, n).';
    y = sr.y0 + sr.amp*sin(2*pi*sr.cycles*u);
    pts = [x y];
end



