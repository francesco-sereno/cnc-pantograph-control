function s = make_timing_law(t, T_total, timing)
    tau = t / T_total;
    tau = max(0, min(tau, 1));
    switch lower(timing.type)
        case 'linear'
            sigma = tau;
        case 'smoothstep'
            sigma = 3*tau.^2 - 2*tau.^3;
        case 'minjerk'
            sigma = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
        otherwise
            error('Unknown timing.type: %s', timing.type);
    end
    s = timing.cycles * sigma;
    % For closed paths, wrap. For open paths, clamp happens in evaluator.
end


