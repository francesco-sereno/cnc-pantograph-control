function r = rms_local(x)
    x = x(isfinite(x));
    r = sqrt(mean(x.^2));
end

