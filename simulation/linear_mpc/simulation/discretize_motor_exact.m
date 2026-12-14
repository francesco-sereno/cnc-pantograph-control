function out = discretize_motor_exact(K, tau, Ts)
    A = [0 1; 0 -1/tau];
    B = [0; K/tau];
    M = expm([A B; zeros(1,3)]*Ts);
    out.Ad = M(1:2,1:2);
    out.Bd = M(1:2,3);
end

