function g = pantograph_points_from_q(q, prm)
    thetaA = q(1);
    thetaB = q(2);
    Lb = prm.Lb;
    Bx = prm.Bx;

    A = [0, 0];
    B = [Bx, 0];
    C = A + Lb*[cos(thetaA), sin(thetaA)];
    D = B + Lb*[-sin(thetaB), cos(thetaB)];
    E = pantograph_fk_branch(q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);

    g = struct('A',A,'B',B,'C',C,'D',D,'E',E);
end



