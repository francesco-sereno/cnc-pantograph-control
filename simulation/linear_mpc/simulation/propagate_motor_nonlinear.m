function [xNext, Veff, isStuck] = propagate_motor_nonlinear(xRow, Vcmd, motor, plantNL, Ts)
    x0 = xRow(:);
    switch lower(plantNL.integrator)
        case 'euler'
            [dx, Veff, isStuck] = motor_rhs_nonlinear(x0, Vcmd, motor, plantNL);
            x1 = x0 + Ts*dx;
        case 'rk4'
            [k1, Veff, isStuck] = motor_rhs_nonlinear(x0, Vcmd, motor, plantNL);
            [k2, ~, ~] = motor_rhs_nonlinear(x0 + 0.5*Ts*k1, Vcmd, motor, plantNL);
            [k3, ~, ~] = motor_rhs_nonlinear(x0 + 0.5*Ts*k2, Vcmd, motor, plantNL);
            [k4, ~, ~] = motor_rhs_nonlinear(x0 + Ts*k3, Vcmd, motor, plantNL);
            x1 = x0 + (Ts/6)*(k1 + 2*k2 + 2*k3 + k4);
        otherwise
            error('Unknown plantNL.integrator: %s', plantNL.integrator);
    end

    if isStuck
        x1(2) = 0;
    end
    xNext = x1(:).';
end


