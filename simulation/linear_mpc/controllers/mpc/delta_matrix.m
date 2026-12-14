function D = delta_matrix(nu, Np)
    D = eye(nu*Np);
    for i = 2:Np
        rows = (i-1)*nu+1:i*nu;
        colsPrev = (i-2)*nu+1:(i-1)*nu;
        D(rows, colsPrev) = -eye(nu);
    end
end


