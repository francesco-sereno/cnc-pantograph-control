function sim = simulate_two_joint_closed_loop(t, qRef, qDotRef, qDdotRef, q0, motorReal, motorCtrl, ctrl, estimator, ff, plantNL, fricComp, Ts)
    N = numel(t);
    qAct = NaN(N,2);
    wAct = NaN(N,2);
    xhat = NaN(N,2,2); % sample, joint, state(theta/omega)
    V = zeros(N,2);          % saturated command sent to plant
    Vfb = zeros(N,2);        % feedback part before saturation
    Vff = zeros(N,2);        % nominal inverse-model feedforward
    Vfrc = zeros(N,2);       % friction compensation part
    Veff = zeros(N,2);       % effective voltage after plant nonlinearities
    stuck = false(N,2);
    sat = false(N,2);

    % Nominal controller/observer model and real plant model are intentionally separate.
    [AdCtrl, BdCtrl] = discretize_two_motor_exact(motorCtrl, Ts);
    [AdPlant, BdPlant] = discretize_two_motor_exact(motorReal, Ts);
    C = [1 0];

    x = [q0(1) 0; q0(2) 0]; % rows: joint A/B, cols: theta/omega
    xh = x;
    eint = [0 0];

    for k = 1:N
        qAct(k,:) = x(:,1).';
        wAct(k,:) = x(:,2).';
        xhat(k,:,:) = xh;

        y = x(:,1);

        switch lower(estimator.type)
            case 'full_state'
                xForCtrl = x;
            case 'observer'
                xForCtrl = xh;
            otherwise
                error('Unknown estimator.type: %s', estimator.type);
        end

        for j = 1:2
            r = qRef(k,j);
            rd = qDotRef(k,j);
            rdd = qDdotRef(k,j);
            [Kctrl_j, tauCtrl_j] = motor_joint_params(motorCtrl, j);
            theta_hat = xForCtrl(j,1);
            omega_hat = xForCtrl(j,2);

            % Feedback controller.
            switch lower(ctrl.type)
                case 'state_feedback'
                    % This is still mainly a regulation/step-tracking law.
                    % For moving references, feedforward is what adds the
                    % nominal velocity/acceleration effort.
                    u_fb = ctrl.Nbar*r - ctrl.k1*theta_hat - ctrl.k2*omega_hat;

                case 'piv'
                    e = r - y(j);
                    eint_candidate = eint(j) + Ts*e;
                    eint_candidate = max(-ctrl.intLimit, min(ctrl.intLimit, eint_candidate));
                    u_fb = ctrl.Kp*e + ctrl.Ki*eint_candidate - ctrl.Kv*omega_hat;

                otherwise
                    error('Unknown ctrl.type: %s', ctrl.type);
            end

            % Nominal inverse-model feedforward.
            u_ff = 0;
            if ff.enabled
                if ff.useVelocity
                    u_ff = u_ff + rd/Kctrl_j;
                end
                if ff.useAcceleration
                    u_ff = u_ff + tauCtrl_j*rdd/Kctrl_j;
                end
                u_ff = ff.gain*u_ff;
            end

            % Friction compensation based on the desired direction of motion
            % by default. Avoid sign(qdot) discontinuities by using tanh.
            u_frc = 0;
            if fricComp.enabled
                if fricComp.useReferenceVelocity
                    wForComp = rd;
                else
                    wForComp = omega_hat;
                end
                u_frc = fricComp.coulombV*tanh(wForComp/max(fricComp.omegaSmooth,1e-9)) + ...
                        fricComp.viscousVperRadps*wForComp;
            end

            u_unsat = u_fb + u_ff + u_frc;
            u_sat = max(-motorReal.Vsat, min(motorReal.Vsat, u_unsat));

            % Anti-windup update for PIV after saturation decision.
            if strcmpi(ctrl.type,'piv')
                e = r - y(j);
                if ~ctrl.antiWindup || abs(u_sat - u_unsat) < 1e-12 || sign(u_unsat) ~= sign(e)
                    eint(j) = eint_candidate;
                end
            end

            Vfb(k,j) = u_fb;
            Vff(k,j) = u_ff;
            Vfrc(k,j) = u_frc;
            V(k,j) = u_sat;
            sat(k,j) = abs(u_sat - u_unsat) > 1e-12;
        end

        % Propagate actual plant and observer to k+1.
        if k < N
            for j = 1:2
                if plantNL.enabled
                    motorReal_j = extract_joint_motor(motorReal, j);
                    [x(j,:), Veff(k,j), stuck(k,j)] = propagate_motor_nonlinear(x(j,:), V(k,j), motorReal_j, plantNL, Ts);
                else
                    rows = (2*j-1):(2*j);
                    x(j,:) = (AdPlant(rows,rows)*x(j,:).' + BdPlant(rows,j)*V(k,j)).';
                    Veff(k,j) = V(k,j);
                end

                switch lower(estimator.type)
                    case 'full_state'
                        xh(j,:) = x(j,:);
                    case 'observer'
                        yhat = C*xh(j,:).';
                        rows = (2*j-1):(2*j);
                        xh(j,:) = (AdCtrl(rows,rows)*xh(j,:).' + BdCtrl(rows,j)*V(k,j) + estimator.Ld*(y(j)-yhat)).';
                end
            end
        end
    end

    if N >= 2
        Veff(N,:) = Veff(N-1,:);
        stuck(N,:) = stuck(N-1,:);
    end

    sim.qAct = qAct;
    sim.wAct = wAct;
    sim.xhat = xhat;
    sim.V = V;
    sim.Vfb = Vfb;
    sim.Vff = Vff;
    sim.Vfrc = Vfrc;
    sim.Veff = Veff;
    sim.stuck = stuck;
    sim.sat = sat;
    sim.motorReal = motorReal;
    sim.motorCtrl = motorCtrl;
end


