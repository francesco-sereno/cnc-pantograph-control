function [Sx, Su] = prediction_matrices(A, B, Np)
    nx = size(A,1); nu = size(B,2);
    Sx = zeros(nx*Np, nx);
    Su = zeros(nx*Np, nu*Np);
    Apow = eye(nx);
    for i = 1:Np
        Apow = A*Apow;
        Sx((i-1)*nx+1:i*nx,:) = Apow;
        for j = 1:i
            Su((i-1)*nx+1:i*nx, (j-1)*nu+1:j*nu) = A^(i-j)*B;
        end
    end
end


