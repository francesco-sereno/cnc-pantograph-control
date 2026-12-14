function [Kj, tauj] = motor_joint_params(motor, j)
    if isfield(motor,'Kvec')
        Kvec = motor.Kvec(:);
        Kj = Kvec(j);
    else
        Kj = motor.K;
    end
    if isfield(motor,'tauVec')
        tauVec = motor.tauVec(:);
        tauj = tauVec(j);
    else
        tauj = motor.tau;
    end
end


