function mj = extract_joint_motor(motor, j)
    [Kj, tauj] = motor_joint_params(motor, j);
    mj = motor;
    mj.K = Kj;
    mj.tau = tauj;
    mj.Kvec = [Kj Kj];
    mj.tauVec = [tauj tauj];
end


