function Qqbar = mpc_build_joint_tracking_weights(qHmat, EHmat, prm, mpc)
%MPC_BUILD_JOINT_TRACKING_WEIGHTS Builds block-diagonal joint tracking weights.
%
% Baseline:
%   Qqbar = blkdiag(Qq, ..., Qq)
%
% Optional Jacobian-shaped Cartesian tracking term:
%   Qq_eff(k) = Qq + J(q_ref(k))' * W_E(k) * J(q_ref(k))
%
% where W_E can be isotropic or tangential/normal in task space.

Np = size(qHmat,1);
Qqbar = zeros(2*Np, 2*Np);
Qbase = mpc.Qq;

useJac = isfield(mpc,'useJacobianCost') && mpc.useJacobianCost;

% Tangents for normal/tangential weighting. If the horizon has repeated points
% near the end of the trajectory, fall back to the previous usable tangent.
if useJac
    tangents = local_tangents_from_E(EHmat);
end

for i = 1:Np
    Qi = Qbase;

    if useJac
        q = qHmat(i,:);
        J = pantograph_numeric_jacobian_fk(q(1), q(2), prm.Lb, prm.Bx, prm.assemblyChoice);

        if all(isfinite(J(:)))
            WE = local_task_weight(i, tangents, mpc);
            Jterm = J.' * WE * J;

            % Numerical symmetrization. This should be PSD when WE is PSD.
            Qi = Qi + 0.5*(Jterm + Jterm.');
        end
    end

    rows = (2*i-1):(2*i);
    Qqbar(rows, rows) = 0.5*(Qi + Qi.');
end
end

function WE = local_task_weight(i, tangents, mpc)
mode = 'isotropic';
if isfield(mpc,'jacobianCostMode') && ~isempty(mpc.jacobianCostMode)
    mode = lower(mpc.jacobianCostMode);
end

switch mode
    case {'tangent_normal','tangential_normal','normal_tangential'}
        wt = mpc.wTaskTangential;
        wn = mpc.wTaskNormal;
        tvec = tangents(i,:).';
        nvec = [-tvec(2); tvec(1)];
        WE = wt*(tvec*tvec.') + wn*(nvec*nvec.');
    otherwise
        WE = mpc.wTaskIso * eye(2);
end
end

function tangents = local_tangents_from_E(E)
Np = size(E,1);
tangents = zeros(Np,2);
last = [1 0];

for i = 1:Np
    if Np == 1
        d = last;
    elseif i == 1
        d = E(2,:) - E(1,:);
    elseif i == Np
        d = E(Np,:) - E(Np-1,:);
    else
        d = E(i+1,:) - E(i-1,:);
    end

    nd = norm(d);
    if nd < 1e-12 || ~all(isfinite(d))
        d = last;
        nd = norm(d);
    end

    tangents(i,:) = d ./ max(nd, eps);
    last = tangents(i,:);
end
end
