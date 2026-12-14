function r = rms_local_print(x)
    x = x(isfinite(x));
    r = sqrt(mean(x.^2));
end
