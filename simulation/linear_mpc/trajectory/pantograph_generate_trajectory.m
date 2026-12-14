function traj = pantograph_generate_trajectory(cfg)
%PANTOGRAPH_GENERATE_TRAJECTORY Cartesian timing -> IK -> joint derivatives.

if isfield(cfg, 'path') && isfield(cfg.path, 'type') && ...
        (strcmpi(cfg.path.type, 'letter_R_exact') || strcmpi(cfg.path.type, 'gcode_exact'))
    traj = pantograph_generate_exact_sampled_trajectory(cfg);
    return;
end

prm = cfg.prm;
Ts = cfg.Ts;
T_total = cfg.T_total;
t = (0:Ts:T_total).';
N = numel(t);

if is_path_aware_timing(cfg.timing)
    qdMaxForTiming = [];
    if isfield(cfg, 'mpc') && isfield(cfg.mpc, 'qdMax')
        qdMaxForTiming = cfg.mpc.qdMax;
    end
    [s, timingInfo] = make_path_aware_timing_law(t, T_total, cfg.timing, cfg.path, prm, cfg.qHome, qdMaxForTiming);
else
    s = make_timing_law(t, T_total, cfg.timing);
    cyclesForInfo = 1.0;
    if isfield(cfg.timing, 'cycles') && ~isempty(cfg.timing.cycles)
        cyclesForInfo = cfg.timing.cycles;
    end
    timingInfo = struct('type', cfg.timing.type, 'T_total', T_total, 'cycles', cyclesForInfo);
end
[Edes, pathGeom] = evaluate_path(cfg.path, s, prm);

modeHome = classify_mode_2d_pantograph(cfg.qHome(1), cfg.qHome(2), prm.Lb, prm.Bx, prm.assemblyChoice);
if ~modeHome.valid
    error('qHome is not a valid closed-chain FK configuration for assemblyChoice = %s.', prm.assemblyChoice);
end

res0 = ik_select_mode_aware_advanced(Edes(1,1), Edes(1,2), cfg.qHome, prm);
if ~res0.success
    error(['Initial IK selection failed from qHome. Try moving the path closer to home, ', ...
           'changing qHome_deg, or loosening minAcceptableClass. Status: %s'], res0.statusText);
end

qDes = NaN(N,2);
EfkDes = NaN(N,2);
detJ = NaN(N,1);
selClass = NaN(N,1);
modeSigns = NaN(N,2);
statusCode = NaN(N,1);

qPrev = res0.qSelected;
failedAt = NaN;

for k = 1:N
    res = ik_select_mode_aware_advanced(Edes(k,1), Edes(k,2), qPrev, prm);
    statusCode(k) = res.statusCode;

    if ~res.success
        failedAt = k;
        fprintf('\nIK failed at k=%d, t=%.4f s, E=[%.4f %.4f] m\n', k, t(k), Edes(k,1), Edes(k,2));
        fprintf('  statusCode = %d\n', res.statusCode);
        fprintf('  statusText = %s\n', res.statusText);
        break;
    end

    qDes(k,:) = res.qSelected;
    selClass(k) = res.selectedClass;

    cand = res.candidateTable(res.selectedCandidateIndex);
    detJ(k) = cand.detJ;
    modeSigns(k,:) = [cand.sL, cand.sR];

    EfkDes(k,:) = pantograph_fk_branch(qDes(k,1), qDes(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
    qPrev = qDes(k,:);
end

if isnan(failedAt)
    validIdx = (1:N).';
else
    validIdx = (1:failedAt-1).';
end
if isempty(validIdx)
    error('No valid IK samples were produced.');
end

t = t(validIdx);
s = s(validIdx);
Edes = Edes(validIdx,:);
qDes = unwrap(qDes(validIdx,:), [], 1);
EfkDes = EfkDes(validIdx,:);
detJ = detJ(validIdx);
selClass = selClass(validIdx);
modeSigns = modeSigns(validIdx,:);
statusCode = statusCode(validIdx);
N = numel(t);

[qDotRaw, qDdotRaw, qDotDes, qDdotDes, qDesForDeriv] = estimate_joint_derivatives(qDes, Ts, cfg.deriv);

traj = struct();
traj.t = t;
traj.s = s;
traj.N = N;
traj.Edes = Edes;
traj.pathGeom = pathGeom;
traj.modeHome = modeHome;
traj.qDes = qDes;
traj.EfkDes = EfkDes;
traj.detJ = detJ;
traj.selClass = selClass;
traj.modeSigns = modeSigns;
traj.statusCode = statusCode;
traj.qDotRaw = qDotRaw;
traj.qDdotRaw = qDdotRaw;
traj.qDotDes = qDotDes;
traj.qDdotDes = qDdotDes;
traj.qDesForDeriv = qDesForDeriv;
traj.timingInfo = timingInfo;
traj.hasHomeLeadin = false;
traj.leadinSamples = 0;
traj.pathStartIndex = 1;

traj = add_home_leadin_to_trajectory(traj, cfg);
end

function tf = is_path_aware_timing(timing)
    names = {'curvature_slowdown','curvature','path_curvature', ...
             'jointvel_slowdown','joint_velocity_slowdown','joint_velocity', ...
             'joint_velocity_limit','jointvel_limit'};
    tf = isfield(timing, 'type') && any(strcmpi(timing.type, names));
end




function traj = pantograph_generate_exact_sampled_trajectory(cfg)
%PANTOGRAPH_GENERATE_EXACT_SAMPLED_TRAJECTORY Use the uploaded sampled path
% directly instead of resampling it through the old s(t)/evaluate_path stack.

prm = cfg.prm;
Ts = cfg.Ts;
switch lower(cfg.path.type)
    case 'letter_r_exact'
        [Edes, exactInfo] = make_letter_R_exact_trajectory(cfg);
    case 'gcode_exact'
        [Edes, exactInfo] = make_gcode_exact_trajectory(cfg);
    otherwise
        error('Unsupported exact sampled trajectory type: %s', cfg.path.type);
end
N = size(Edes, 1);
t = (0:N-1).' * Ts;
s = NaN(N,1);
if isfield(exactInfo, 'Nhoming') && exactInfo.Nhoming < N
    Nd = N - exactInfo.Nhoming;
    s(exactInfo.Nhoming+1:end) = linspace(0, 1, Nd).';
end

modeHome = classify_mode_2d_pantograph(cfg.qHome(1), cfg.qHome(2), prm.Lb, prm.Bx, prm.assemblyChoice);
if ~modeHome.valid
    error('qHome is not a valid closed-chain FK configuration for assemblyChoice = %s.', prm.assemblyChoice);
end

% Match the uploaded processing script as closely as possible: start the
% sequential IK selector at q_start = [0;0], and use the uploaded local IK
% implementation with its same singularity margin and selection logic.
[qDesRaw, isSafe] = process_trajectory_to_joint_space(Edes, cfg.qHome(:));
if ~isSafe
    error('The exact uploaded letter-R trajectory failed IK safety checks. Inspect process_trajectory_to_joint_space diagnostics.');
end
qDes = unwrap(qDesRaw, [], 1);

EfkDes = NaN(N,2);
detJ = NaN(N,1);
selClass = 4*ones(N,1);
modeSigns = NaN(N,2);
statusCode = zeros(N,1);
for k = 1:N
    EfkDes(k,:) = pantograph_fk_branch(qDes(k,1), qDes(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
    J = pantograph_numeric_jacobian_fk(qDes(k,1), qDes(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
    detJ(k) = det(J);
    modeK = classify_mode_2d_pantograph(qDes(k,1), qDes(k,2), prm.Lb, prm.Bx, prm.assemblyChoice);
    if modeK.valid
        modeSigns(k,:) = [modeK.sL, modeK.sR];
    end
end

[qDotRaw, qDdotRaw, qDotDes, qDdotDes, qDesForDeriv] = estimate_joint_derivatives(qDes, Ts, cfg.deriv);

traj = struct();
traj.t = t;
traj.s = s;
traj.N = N;
traj.Edes = Edes;
traj.pathGeom = struct('type','sampled_exact','source',exactInfo.source, 'pathType', cfg.path.type);
traj.modeHome = modeHome;
traj.qDes = qDes;
traj.EfkDes = EfkDes;
traj.detJ = detJ;
traj.selClass = selClass;
traj.modeSigns = modeSigns;
traj.statusCode = statusCode;
traj.qDotRaw = qDotRaw;
traj.qDdotRaw = qDdotRaw;
traj.qDotDes = qDotDes;
traj.qDdotDes = qDdotDes;
traj.qDesForDeriv = qDesForDeriv;
traj.timingInfo = exactInfo;
traj.hasHomeLeadin = true;
traj.leadinSamples = exactInfo.Nhoming;
traj.leadinTime = (exactInfo.Nhoming - 1) * Ts;
traj.leadinSpace = 'cartesian_exact_uploaded';
traj.pathStartIndex = exactInfo.pathStartIndex;
traj.qHomeUsed = cfg.qHome(:).';
traj.qPathStart = qDes(exactInfo.pathStartIndex,:);
traj.EHomeUsed = Edes(1,:);
traj.EPathStart = Edes(exactInfo.pathStartIndex,:);
end
