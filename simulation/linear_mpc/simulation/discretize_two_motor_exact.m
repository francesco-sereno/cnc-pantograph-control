function [Ad, Bd] = discretize_two_motor_exact(motor, Ts)
    if isfield(motor,'Kvec'), Kvec = motor.Kvec(:); else, Kvec = [motor.K; motor.K]; end
    if isfield(motor,'tauVec'), tauVec = motor.tauVec(:); else, tauVec = [motor.tau; motor.tau]; end
    d1 = discretize_motor_exact(Kvec(1), tauVec(1), Ts);
    d2 = discretize_motor_exact(Kvec(2), tauVec(2), Ts);
    Ad = zeros(4,4); Bd = zeros(4,2);
    Ad(1:2,1:2) = d1.Ad; Bd(1:2,1) = d1.Bd;
    Ad(3:4,3:4) = d2.Ad; Bd(3:4,2) = d2.Bd;
end


