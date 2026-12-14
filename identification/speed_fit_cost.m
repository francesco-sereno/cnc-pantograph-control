function J = speed_fit_cost(p, t, u, y)

    K   = p(1);
    tau = p(2);

    if tau <= 0
        J = 1e12;
        return;
    end

    t = t(:);
    u = u(:);
    y = y(:);
    
    % TF fitting
    %s = tf('s');
    %G = K / ((tau*s + 1));
    %yhat = lsim(G, u, t);
    
    % SS Fitting
    A = -1/tau;
    B =  K/tau;
    C =  1;
    D =  0;
    Gss = ss(A,B,C,D);
    yhat = lsim(Gss, u, t, y(1));   % x0 = omega(0)
    yhat = yhat(:);

    err = y - yhat;
    J = sum(err.^2);

    if ~isfinite(J)
        J = 1e12;
    end
end