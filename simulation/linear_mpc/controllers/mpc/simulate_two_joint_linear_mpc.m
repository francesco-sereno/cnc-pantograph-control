function sim = simulate_two_joint_linear_mpc(t, qRef, qDotRef, q0, motorReal, motorMPC, mpc, Ts, ERef, prm, plantNL, estimator)
    % Centralized linear MPC for two independent first-order voltage-to-speed motors.
    %
    % Two prediction/control parameterizations are supported:
    %   1) Standard coarse-grid MPC, useMoveBlocking=false:
    %        prediction sample = controller update/sample = mpc.TsMPC.
    %        Np unique voltage vectors are optimized and held by ZOH between solves.
    %   2) Fine-grid prediction with move-blocking, useMoveBlocking=true:
    %        prediction sample = mpc.TsPred, normally Ts = 0.002 s.
    %        blockPattern expands Nc unique voltage vectors to NpFull prediction samples.
    %        The first optimized move is applied for blockPattern(1) prediction samples.
    %
    % The QP prediction model always uses the nominal linear motorMPC model. If
    % plantNL.enabled is true, only the simulated real plant is propagated with the
    % nonlinear friction/dead-zone model; the MPC prediction remains nominal linear.

    if exist('quadprog','file') ~= 2
        error('simulate_two_joint_linear_mpc requires quadprog from Optimization Toolbox.');
    end

    N = numel(t);
    nx = 4; nu = 2; %#ok<NASGU>

    if nargin < 9 || isempty(ERef)
        ERef = NaN(N,2);
    end
    if nargin < 10 || isempty(prm)
        prm = struct();
    end
    if nargin < 11 || isempty(plantNL)
        plantNL = struct('enabled',false);
    end
    if nargin < 12 || isempty(estimator)
        estimator = struct('type','full_state');
    end
    if ~isfield(estimator,'type') || isempty(estimator.type)
        estimator.type = 'full_state';
    end
    usePlantNL = isfield(plantNL,'enabled') && plantNL.enabled;

    useMoveBlocking = isfield(mpc,'useMoveBlocking') && mpc.useMoveBlocking;

    if useMoveBlocking
        if ~isfield(mpc,'blockPattern') || isempty(mpc.blockPattern)
            error('mpc.useMoveBlocking=true requires mpc.blockPattern, e.g. 5*ones(1,10).');
        end
        blockPattern = round(mpc.blockPattern(:).');
        if any(blockPattern < 1) || any(abs(blockPattern - mpc.blockPattern(:).') > 0)
            error('mpc.blockPattern must contain positive integers.');
        end

        if isfield(mpc,'TsPred') && ~isempty(mpc.TsPred)
            TsPred = mpc.TsPred;
        else
            TsPred = Ts;
        end
        predEvery = max(1, round(TsPred/Ts));
        TsPredEff = predEvery*Ts;
        if abs(TsPredEff - TsPred) > 1e-12
            warning('mpc.TsPred=%.6g is not an integer multiple of Ts=%.6g. Using effective TsPred=%.6g.', TsPred, Ts, TsPredEff);
        end

        NpFull = sum(blockPattern);
        Nc = numel(blockPattern);
        mpcUpdateEvery = blockPattern(1)*predEvery;
        TsMPCeff = mpcUpdateEvery*Ts;
        [Mblk, moveIndex] = blocking_matrix(nu, blockPattern); %#ok<ASGLU>
        nDecisionMoves = Nc;
        NpForWeights = NpFull;
    else
        if isfield(mpc,'TsMPC') && ~isempty(mpc.TsMPC)
            TsMPC = mpc.TsMPC;
        else
            TsMPC = Ts;
        end
        mpcUpdateEvery = max(1, round(TsMPC/Ts));
        TsMPCeff = mpcUpdateEvery*Ts;
        if abs(TsMPCeff - TsMPC) > 1e-12
            warning('mpc.TsMPC=%.6g is not an integer multiple of Ts=%.6g. Using effective TsMPC=%.6g.', TsMPC, Ts, TsMPCeff);
        end

        TsPredEff = TsMPCeff;
        predEvery = mpcUpdateEvery;
        NpFull = mpc.Np;
        Nc = NpFull;
        Mblk = speye(nu*NpFull);
        nDecisionMoves = Nc;
        NpForWeights = NpFull;
        blockPattern = ones(1,Nc);
    end

    % Plant propagation model at the fast simulation/control step for the nominal
    % linear plant. This remains available even when the optional nonlinear plant
    % propagation is enabled.
    [AdPlant, BdPlant] = discretize_two_motor_exact(motorReal, Ts);

    % Prediction model at the prediction grid sample time. In move-blocking mode
    % this is usually the fast Ts=2 ms grid; otherwise it is the coarse TsMPC grid.
    [AdPred, BdPred] = discretize_two_motor_exact(motorMPC, TsPredEff);

    Cq = [1 0 0 0; 0 0 1 0];
    Cv = [0 1 0 0; 0 0 0 1];

    qAct = NaN(N,2); wAct = NaN(N,2);
    xhatLog = NaN(N,2,2);
    V = zeros(N,2); Vfb = zeros(N,2); Vff = zeros(N,2); Vfrc = zeros(N,2);
    Veff = zeros(N,2); sat = false(N,2); stuck = false(N,2);
    exitflag = NaN(N,1);
    solveTime = NaN(N,1);
    qpIters = NaN(N,1);
    didSolve = false(N,1);

    x = [q0(1); 0; q0(2); 0];
    xhat = x;            % observer state used when cfg.estimator.type='observer'
    Cobs = [1 0];
    [AdObs, BdObs] = discretize_two_motor_exact(motorMPC, Ts);
    if strcmpi(estimator.type,'observer') && ~isfield(estimator,'Ld')
        error('cfg.estimator.type=''observer'' requires cfg.estimator.Ld.');
    end
    if strcmpi(estimator.type,'observer')
        if ~isfield(estimator,'Ld1') || isempty(estimator.Ld1)
            estimator.Ld1 = estimator.Ld;
        end
    end

    uPrev = [0;0];       % previous voltage actually sent to plant
    uHold = [0;0];       % voltage held between MPC updates
    UprevSol = zeros(nu*nDecisionMoves,1);

    % Full-grid prediction matrices first: X = Sx*x0 + SuFull*Ufull.
    [Sx, SuFull] = prediction_matrices(AdPred, BdPred, NpFull);

    % Control parameterization. Without move-blocking, Mblk=I and Ufull=U.
    % With move-blocking, Ufull = Mblk*Ublocked, so Su = SuFull*Mblk.
    Su = SuFull*Mblk;

    Cqbar = kron(eye(NpFull), Cq);
    Cvbar = kron(eye(NpFull), Cv);
    Ddu = delta_matrix(nu, nDecisionMoves);

    % Qqbar can be constant or rebuilt at each MPC solve if Jacobian-shaped
    % task-space weights are enabled. Qv/Ru/Rdu remain constant here.
    QqbarConst = kron(eye(NpForWeights),mpc.Qq);
    Qvbar = kron(eye(NpForWeights),mpc.Qv);

    % Input magnitude cost is applied over the expanded full prediction grid.
    % This keeps the physical meaning similar between coarse and move-blocked MPC:
    % if a move is held for many fine samples, it is penalized for many samples.
    RubarFull = kron(eye(NpFull),mpc.Ru);
    RuDecision = Mblk.'*RubarFull*Mblk;

    % Delta-u cost is applied between unique decision moves.
    Rdubar = kron(eye(nDecisionMoves),mpc.Rdu);
    useTimeVaryingQq = isfield(mpc,'useJacobianCost') && mpc.useJacobianCost;

    Aq = Cqbar*Su;
    Av = Cvbar*Su;

    Hconst_noQq = 2*(Su.'*Cvbar.'*Qvbar*Cvbar*Su + ...
                    RuDecision + ...
                    Ddu.'*Rdubar*Ddu);
    Hbase = 2*(Su.'*Cqbar.'*QqbarConst*Cqbar*Su) + Hconst_noQq;
    Hbase = 0.5*(Hbase + Hbase.') + 1e-9*eye(size(Hbase));

    % Prebuild the constant left-hand side of inequality constraints.
    Aineq = [Ddu; -Ddu];
    if isfield(mpc,'useJointBox') && mpc.useJointBox
        Aineq = [Aineq; Aq; -Aq]; %#ok<AGROW>
    end
    if isfield(mpc,'useVelocityBox') && mpc.useVelocityBox
        Aineq = [Aineq; Av; -Av]; %#ok<AGROW>
    end

    lb = repmat(mpc.Vmin, nDecisionMoves, 1);
    ub = repmat(mpc.Vmax, nDecisionMoves, 1);

    if isfield(mpc,'solverAlgorithm') && ~isempty(mpc.solverAlgorithm)
        alg = mpc.solverAlgorithm;
    else
        alg = 'active-set';
    end
    opts = optimoptions('quadprog','Display',mpc.solverDisplay,'Algorithm',alg);

    for k = 1:N
        qAct(k,:) = [x(1), x(3)];
        wAct(k,:) = [x(2), x(4)];
        xhatLog(k,1,:) = xhat(1:2);
        xhatLog(k,2,:) = xhat(3:4);

        switch lower(estimator.type)
            case 'full_state'
                xForMpc = x;
            case 'observer'
                xForMpc = xhat;
            otherwise
                error('Unknown estimator.type for MPC simulation: %s', estimator.type);
        end

        solveNow = (k == 1) || (mod(k-1, mpcUpdateEvery) == 0);

        if solveNow
            didSolve(k) = true;

            % Build horizon references at future prediction ticks. In coarse mode
            % these are future MPC ticks. In move-blocking mode these are fine-grid
            % prediction ticks, while the input has only Nc unique blocked moves.
            idx = k + (1:NpFull)*predEvery;
            idx = min(idx, N);
            qHmat = qRef(idx,:);
            vHmat = qDotRef(idx,:);
            EHmat = ERef(idx,:);
            qH = reshape(qHmat.', [], 1);
            vH = reshape(vHmat.', [], 1);

            if useTimeVaryingQq
                Qqbar = mpc_build_joint_tracking_weights(qHmat, EHmat, prm, mpc);
                Hqp = 2*(Su.'*Cqbar.'*Qqbar*Cqbar*Su) + Hconst_noQq;
                Hqp = 0.5*(Hqp + Hqp.') + 1e-9*eye(size(Hqp));
            else
                Qqbar = QqbarConst;
                Hqp = Hbase;
            end

            X0 = Sx*xForMpc;
            eQ0 = Cqbar*X0 - qH;
            eV0 = Cvbar*X0 - vH;

            f = 2*(Su.'*Cqbar.'*Qqbar*eQ0 + ...
                   Su.'*Cvbar.'*Qvbar*eV0);

            % Delta-u constraints/cost between unique moves. dVmax/dVmin are per
            % decision move, not per fine prediction sample.
            duOffset = zeros(nu*nDecisionMoves,1);
            duOffset(1:nu) = -uPrev;
            f = f + 2*Ddu.'*Rdubar*duOffset;

            bineq = [repmat(mpc.dVmax,nDecisionMoves,1) - duOffset; ...
                    -repmat(mpc.dVmin,nDecisionMoves,1) + duOffset];

            if isfield(mpc,'useJointBox') && mpc.useJointBox
                bqMax = repmat(mpc.qMax,NpFull,1) - Cqbar*Sx*xForMpc;
                bqMin = -repmat(mpc.qMin,NpFull,1) + Cqbar*Sx*xForMpc;
                bineq = [bineq; bqMax; bqMin]; %#ok<AGROW>
            end

            if isfield(mpc,'useVelocityBox') && mpc.useVelocityBox
                bvMax = repmat(mpc.qdMax,NpFull,1) - Cvbar*Sx*xForMpc;
                bvMin = -repmat(mpc.qdMin,NpFull,1) + Cvbar*Sx*xForMpc;
                bineq = [bineq; bvMax; bvMin]; %#ok<AGROW>
            end

            x0qp = [];
            if isfield(mpc,'warmStart') && mpc.warmStart
                x0qp = UprevSol;
            end

            ticQP = tic;
            [Usol,~,ef,qpOutput] = quadprog(Hqp, f, Aineq, bineq, [], [], lb, ub, x0qp, opts);
            solveTime(k) = toc(ticQP);
            exitflag(k) = ef;
            if isstruct(qpOutput) && isfield(qpOutput,'iterations')
                qpIters(k) = qpOutput.iterations;
            end

            if isempty(Usol) || ef <= 0
                % Safe fallback: hold previous command clipped to voltage limits.
                uHold = min(max(uPrev, mpc.Vmin), mpc.Vmax);
            else
                uHold = Usol(1:nu);
                if isfield(mpc,'warmStart') && mpc.warmStart
                    % Shifted warm start across unique decision moves:
                    % [u0,u1,...,uNc-1] -> [u1,...,uNc-1,uNc-1].
                    UprevSol = [Usol(nu+1:end); Usol(end-nu+1:end)];
                end
            end
        end

        u = uHold;
        V(k,:) = u.';
        Vfb(k,:) = u.';
        sat(k,:) = abs(u(:)) >= (motorReal.Vsat - 1e-10);

        if k < N
            % Simulink observer timing equivalent: at sample k, the observer
            % correction uses the currently measured position y_k and input u_k,
            % then its Unit Delay state becomes xhat_{k+1}. The plant is then
            % propagated to x_{k+1}. The previous implementation corrected with
            % y_{k+1}, which gave MATLAB one fast-sample of preview/cheating.
            yMeasNow = [x(1); x(3)];

            switch lower(estimator.type)
                case 'full_state'
                    % For full-state mode, the next controller step sees the
                    % next true plant state, as before.
                case 'observer'
                    xhatNext = xhat;
                    rows = 1:2;
                    yhat = Cobs*xhat(rows);
                    xhatNext(rows) = AdObs(rows,rows)*xhat(rows) + BdObs(rows,1)*u(1) + estimator.Ld(:)*(yMeasNow(1) - yhat);
                    rows = 3:4;
                    yhat = Cobs*xhat(rows);
                    xhatNext(rows) = AdObs(rows,rows)*xhat(rows) + BdObs(rows,2)*u(2) + estimator.Ld1(:)*(yMeasNow(2) - yhat);
                otherwise
                    error('Unknown estimator.type for MPC simulation: %s', estimator.type);
            end

            if usePlantNL
                xA = [x(1), x(2)];
                xB = [x(3), x(4)];
                motorA = extract_joint_motor(motorReal, 1);
                motorB = extract_joint_motor(motorReal, 2);
                [xA1, Veff(k,1), stuck(k,1)] = propagate_motor_nonlinear(xA, u(1), motorA, plantNL, Ts);
                [xB1, Veff(k,2), stuck(k,2)] = propagate_motor_nonlinear(xB, u(2), motorB, plantNL, Ts);
                x = [xA1(1); xA1(2); xB1(1); xB1(2)];
            else
                x = AdPlant*x + BdPlant*u;
                Veff(k,:) = u.';
            end

            switch lower(estimator.type)
                case 'full_state'
                    xhat = x;
                case 'observer'
                    xhat = xhatNext;
            end
            uPrev = u;
        end
    end

    if ~usePlantNL
        Veff(:,:) = V;
    end

    sim.qAct = qAct;
    sim.wAct = wAct;
    sim.xhat = xhatLog;
    sim.V = V;
    sim.Vfb = Vfb;
    sim.Vff = Vff;
    sim.Vfrc = Vfrc;
    sim.Veff = Veff;
    sim.stuck = stuck;
    sim.sat = sat;
    sim.mpcExitflag = exitflag;
    sim.mpcSolveTime = solveTime;
    sim.mpcIterations = qpIters;
    sim.mpcDidSolve = didSolve;
    sim.mpcUpdateEvery = mpcUpdateEvery;
    sim.TsMPCeff = TsMPCeff;
    sim.TsPredEff = TsPredEff;
    sim.mpcUseMoveBlocking = useMoveBlocking;
    sim.mpcBlockPattern = blockPattern;
    sim.mpcPredictionSteps = NpFull;
    sim.mpcDecisionMoves = nDecisionMoves;
    sim.motorReal = motorReal;
    sim.motorMPC = motorMPC;
    sim.estimatorType = estimator.type;
end
