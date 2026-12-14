function ref = slx_prepare_reference_tables(cfg)
%SLX_PREPARE_REFERENCE_TABLES Precompute fixed reference arrays for Simulink MPC.
%
% This is the recommended first Simulink/QUARC workflow: generate the Cartesian
% path, timing law, IK sequence, joint derivatives, and tangent/normal vectors
% offline in MATLAB, then let Simulink only preview fixed-size table slices.
%
% Required project folders must be on the MATLAB path before calling this.

traj = pantograph_generate_trajectory(cfg);

Ts = cfg.Ts;
t = traj.t(:);
E = traj.Edes;
q = traj.qDes;
qd = traj.qDotDes;

% Tangent/normal from Cartesian reference samples.
N = numel(t);
dE = zeros(N,2);
if N >= 2
    dE(1,:) = (E(2,:) - E(1,:))/Ts;
    dE(N,:) = (E(N,:) - E(N-1,:))/Ts;
end
for k = 2:N-1
    dE(k,:) = (E(k+1,:) - E(k-1,:))/(2*Ts);
end
T = zeros(N,2);
Nor = zeros(N,2);
lastT = [1 0];
for k = 1:N
    v = dE(k,:);
    nv = hypot(v(1),v(2));
    if nv > 1e-12
        tk = v/nv;
        lastT = tk;
    else
        tk = lastT;
    end
    T(k,:) = tk;
    Nor(k,:) = [-tk(2), tk(1)];
end

ref = struct();
ref.Ts = Ts;
ref.T_total = t(end);
ref.t = t;
ref.E = E;
ref.q = q;
ref.qd = qd;
ref.T = T;
ref.N = Nor;
ref.Nsamples = N;
ref.NpFull = sum(round(cfg.mpc.blockPattern(:)));
ref.Nc = numel(cfg.mpc.blockPattern);
ref.blockPattern = round(cfg.mpc.blockPattern(:)).';
ref.pathType = cfg.path.type;
ref.timingType = cfg.timing.type;
if isfield(cfg, 'startMode') && isfield(cfg.startMode, 'type')
    ref.startMode = cfg.startMode.type;
else
    ref.startMode = 'path_start';
end
if isfield(traj, 'pathStartIndex')
    ref.pathStartIndex = traj.pathStartIndex;
else
    ref.pathStartIndex = 1;
end
if isfield(traj, 'hasHomeLeadin')
    ref.hasHomeLeadin = traj.hasHomeLeadin;
else
    ref.hasHomeLeadin = false;
end
if isfield(traj, 'timingInfo')
    ref.timingInfo = traj.timingInfo;
end

fprintf('Prepared Simulink reference table: %d samples, %.3f s, path=%s, timing=%s, start=%s, NpFull=%d, Nc=%d.\n', ...
    N, ref.T_total, ref.pathType, ref.timingType, ref.startMode, ref.NpFull, ref.Nc);
end
