function traj = add_home_leadin_to_trajectory(traj, cfg)
%ADD_HOME_LEADIN_TO_TRAJECTORY Prepend a smooth joint-space move home -> path start.
%
% The lead-in is generated in joint space for robustness: qHome is connected to
% the first IK-selected path configuration by a minimum-jerk blend.  FK is then
% used to obtain the visible Cartesian lead-in.  This avoids the old behavior
% where simInit='home' caused an artificial jump from qHome to qPathStart.

if ~isfield(cfg, 'startMode') || ~isfield(cfg.startMode, 'type') || ...
        ~strcmpi(cfg.startMode.type, 'home_leadin')
    traj.hasHomeLeadin = false;
    traj.leadinSamples = 0;
    return;
end

Ts = cfg.Ts;
Tlead = getfield_default(cfg.startMode, 'leadinTime', 3.0);
Tlead = max(0, Tlead);
if Tlead < Ts
    traj.hasHomeLeadin = false;
    traj.leadinSamples = 0;
    warning('home_leadin requested but leadinTime < Ts; no lead-in was added.');
    return;
end

q0 = cfg.qHome(:).';
q1 = traj.qDes(1,:);
dq = angle_diff_vec(q1, q0);

% Include both endpoints locally, then drop the final point before appending the
% main path.  This avoids duplicate time/reference samples at the join.
tLeadLocal = (0:Ts:Tlead).';
tau = max(0, min(tLeadLocal/Tlead, 1));
sigma = 10*tau.^3 - 15*tau.^4 + 6*tau.^5;
qLead = bsxfun(@plus, q0, bsxfun(@times, sigma, dq));
qLead = unwrap(qLead, [], 1);

NleadLocal = numel(tLeadLocal);
ELead = NaN(NleadLocal,2);
detLead = NaN(NleadLocal,1);
classLead = zeros(NleadLocal,1);
modeLead = NaN(NleadLocal,2);
statusLead = zeros(NleadLocal,1);
for k = 1:NleadLocal
    ELead(k,:) = pantograph_fk_branch(qLead(k,1), qLead(k,2), cfg.prm.Lb, cfg.prm.Bx, cfg.prm.assemblyChoice);
    J = pantograph_numeric_jacobian_fk(qLead(k,1), qLead(k,2), cfg.prm.Lb, cfg.prm.Bx, cfg.prm.assemblyChoice);
    detLead(k) = det(J);
    mode = classify_mode_2d_pantograph(qLead(k,1), qLead(k,2), cfg.prm.Lb, cfg.prm.Bx, cfg.prm.assemblyChoice);
    if mode.valid
        modeLead(k,:) = [mode.sL, mode.sR];
    end
end

% Drop final duplicate at the boundary.  The main path first point is exactly
% q1, and the lead-in arrives with zero velocity because of minimum jerk.
keepLead = 1:(NleadLocal-1);
NL = numel(keepLead);
if NL <= 0
    traj.hasHomeLeadin = false;
    traj.leadinSamples = 0;
    return;
end

tMainShifted = traj.t + tLeadLocal(end);
traj.t = [tLeadLocal(keepLead); tMainShifted];

% s is a path-progress variable for the drawing path, so the lead-in is marked
% with NaN rather than pretending that it belongs to the drawing arclength.
traj.s = [NaN(NL,1); traj.s(:)];
traj.Edes = [ELead(keepLead,:); traj.Edes];
traj.EfkDes = [ELead(keepLead,:); traj.EfkDes];
traj.qDes = [qLead(keepLead,:); traj.qDes];
traj.detJ = [detLead(keepLead); traj.detJ];
traj.selClass = [classLead(keepLead); traj.selClass];
traj.modeSigns = [modeLead(keepLead,:); traj.modeSigns];
traj.statusCode = [statusLead(keepLead); traj.statusCode];
traj.N = numel(traj.t);

traj.hasHomeLeadin = true;
traj.leadinSamples = NL;
traj.leadinTime = Tlead;
traj.leadinSpace = 'joint';
traj.pathStartIndex = NL + 1;
traj.qHomeUsed = q0;
traj.qPathStart = q1;
traj.EHomeUsed = ELead(1,:);
traj.EPathStart = traj.Edes(traj.pathStartIndex,:);

% Recompute derivatives on the full appended trajectory.  This keeps derivative
% estimates consistent across the boundary instead of stitching two derivative
% arrays with potentially mismatched endpoint values.
[traj.qDotRaw, traj.qDdotRaw, traj.qDotDes, traj.qDdotDes, traj.qDesForDeriv] = ...
    estimate_joint_derivatives(traj.qDes, Ts, cfg.deriv);
end

function val = getfield_default(s, name, defaultVal)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
    val = s.(name);
else
    val = defaultVal;
end
end
