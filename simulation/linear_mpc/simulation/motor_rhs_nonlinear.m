function [dx, Veff, isStuck] = motor_rhs_nonlinear(x, Vcmd, motor, plantNL)
    w = x(2);

    % Subtractive input dead-zone: command must first overcome electronics/
    % amplifier low-voltage dead-zone before reaching the ideal motor model.
    Vdz = sign(Vcmd)*max(abs(Vcmd) - plantNL.inputDeadzoneV, 0);

    % Static sticking condition near zero speed.
    isStuck = abs(w) < plantNL.omegaStick && abs(Vdz) < plantNL.staticBreakawayV;
    if isStuck
        Veff = 0;
        dx = [0; 0];
        return;
    end

    Vfric = plantNL.coulombV*tanh(w/max(plantNL.omegaSmooth,1e-9)) + ...
             plantNL.viscousVperRadps*w;
    Veff = Vdz - Vfric;

    dx = [w; (-w + motor.K*Veff)/motor.tau];
end


