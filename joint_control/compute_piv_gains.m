function [Kp, Ki, Kv] = compute_piv_gains(K_plant, tau_plant, po_target, ts_target)
    % compute_piv_gains calculates P and V gains for a 2nd order plant
    % Usage: [Kp, Kv] = compute_piv_gains(1.0, 5, 1.52, 0.042)
    
    % 1. Calculate required Damping Ratio (zeta) from Percent Overshoot
    if po_target > 0
        zeta = -log(po_target/100) / sqrt(pi^2 + log(po_target/100)^2);
    else
        zeta = 1.0; % Critically damped if 0 overshoot requested
    end
    
    % 2. Calculate required Natural Frequency (wn) from Settling Time (2% criteria)
    % Formula: ts = 4 / (zeta * wn)
    wn = 4 / (zeta * ts_target);
    
    % 3. Map to PIV Gains
    % Based on characteristic eq: s^2 + ((1 + K*Kv)/tau)*s + (K*Kp/tau) = 0
    Kp = (wn^2 * tau_plant) / K_plant;
    Kv = (2 * zeta * wn * tau_plant - 1) / K_plant;
    Ki = Kp * (wn / 5);
    
    % Validation output
    fprintf('--- Design Results ---\n');
    fprintf('Target Zeta: %.3f\n', zeta);
    fprintf('Target Wn  : %.3f rad/s\n', wn);
    fprintf('Computed Kp: %.3f\n', Kp);
    fprintf('Computed Ki: %.3f\n', Ki);
    fprintf('Computed Kv: %.3f\n', Kv);
    
    if Kv < 0
        warning('The requested settling time is too slow for this plant; Kv resulted in a negative value.');
    end
end