function cfg = pantograph_default_config()
%PANTOGRAPH_DEFAULT_CONFIG Central place for all experiment parameters.
% Edit this file for geometry, path, controller, motor, MPC, plotting, and animation settings.

% Robot geometry
cfg.prm.Lb = 0.127;
cfg.prm.Bx = 0.254;
cfg.prm.assemblyChoice = 'upper';
cfg.prm.thetaA_lim_deg = [-180, 180];
cfg.prm.thetaB_lim_deg = [-180, 180];

% Home / starting measured robot configuration
cfg.qHome_deg = [0, 0];
cfg.qHome = deg2rad(cfg.qHome_deg(:)).';

% IK selector policy
cfg.prm.useJacobianTest    = true;
cfg.prm.singMarginAbs      = 1e-4;
cfg.prm.colCosThreshold    = 0.97;
cfg.prm.ikFkTol            = 1e-8;
cfg.prm.minAcceptableClass = 4;
cfg.prm.preferSameMode     = true;

% Time base
cfg.Ts = 0.002;
cfg.T_total = 18.474; % overwritten by exact sampled trajectory duration

% Path settings
% circle, line, polyline, rounded_rectangle, figure8, sine_ribbon, marta...
% emre, seko, polimi_logo...
% workspace_lissajous, workspace_sweep, workspace_perimeter, workspace_clover 
cfg.path.type = 'letter_R_exact';
% For the uploaded G-code pipeline, set:
%   cfg.path.type = 'gcode_exact';
% and put the .gcode file in the project root/trajectory folder, or set
% cfg.path.gcode.filename to an absolute path.  The current default stays on
% letter_R_exact because the referenced logo-tux-svgrepo-com.gcode file was
% not included in the uploaded files.
cfg.path.closed = false;

% Uploaded G-code trajectory generator defaults. These match
% trajectory_generator_from_gcode.m unless you edit them here.
cfg.path.gcode.filename = 'logo-tux-svgrepo-com.gcode';
cfg.path.gcode.T_draw = 20.0;
cfg.path.gcode.sharp_angle_threshold = 40.0;
cfg.path.gcode.robot_resting_pos = [0.127, 0.127];
cfg.path.gcode.T_home = 2.0;
cfg.path.gcode.workspace_center = [0.127, 0.127];
cfg.path.gcode.envelope_size = 0.10;
cfg.path.gcode.doPlot = false;
cfg.path.circle.center = [0.127, 0.135];
cfg.path.circle.radius = 0.035;
cfg.path.line.p0 = [0.095, 0.130];
cfg.path.line.p1 = [0.160, 0.150];
cfg.path.polyline.points = [
    0.095 0.115
    0.160 0.115
    0.160 0.155
    0.095 0.155
    0.095 0.115];
cfg.path.roundedRect.center = [0.127, 0.135];
cfg.path.roundedRect.width  = 0.060;
cfg.path.roundedRect.height = 0.040;
cfg.path.roundedRect.cornerRadius = 0.008;
cfg.path.roundedRect.nPerCorner = 40;
cfg.path.roundedRect.nPerEdge = 60;
cfg.path.figure8.center = [0.127, 0.135];
cfg.path.figure8.width  = 0.080;
cfg.path.figure8.height = 0.045;
cfg.path.sineRibbon.x0 = 0.085;
cfg.path.sineRibbon.x1 = 0.170;
cfg.path.sineRibbon.y0 = 0.135;
cfg.path.sineRibbon.amp = 0.022;
cfg.path.sineRibbon.cycles = 2.0;
cfg.path.marta.center = [0.127, 0.135];
cfg.path.marta.width  = 0.105;
cfg.path.marta.height = 0.048;
cfg.path.marta.nPerSegment = 18;
cfg.path.marta.cornerRadius = 0.0035;
cfg.path.marta.previewPoints = true;

% Large single-stroke lowercase writing path.  This is intentionally much less
% dense than the Polimi logo and larger than the MARTA block-letter path.
cfg.path.emre.center = [0.127, 0.135];
cfg.path.emre.width  = 0.160;
cfg.path.emre.height = 0.064;
cfg.path.emre.nPerBezier = 42;
cfg.path.emre.smoothWindow = 5;
cfg.path.emre.slant = 0.03;

% Same handwriting generator style for SEKO.  Switch cfg.path.type = 'seko'
% to run this one.
cfg.path.seko.center = [0.127, 0.128];
cfg.path.seko.width  = 0.160;
cfg.path.seko.height = 0.070;
cfg.path.seko.nPerBezier = 42;
cfg.path.seko.smoothWindow = 5;
cfg.path.seko.slant = 0.02;

cfg.path.polimiLogo.center = [0.127, 0.132];
cfg.path.polimiLogo.height = 0.092;
cfg.path.polimiLogo.width = [];
cfg.path.polimiLogo.preserveAspect = true;
cfg.path.polimiLogo.safetyScale = 0.94;
cfg.path.polimiLogo.nDensifyPerSegment = 1;
cfg.path.polimiLogo.smoothWindow = 0;
cfg.path.polimiLogo.printBounds = true;

% Large validation paths generated in joint space and mapped through FK.
% These stay inside one connected joint-space region by construction, then are
% tracked as Cartesian end-effector references.
cfg.path.jointWorkspace.centerDeg = [-25, 0];
cfg.path.jointWorkspace.ampDeg    = [70, 55];
cfg.path.jointWorkspace.qMinDeg   = [-18, -33];%[-95, -55];
cfg.path.jointWorkspace.qMaxDeg   = [30, 38];%[ 45,  55];
cfg.path.jointWorkspace.n = 900;
cfg.path.jointWorkspace.smoothWindow = 11;
cfg.path.jointWorkspace.lissajousFreq = [1, 2];
cfg.path.jointWorkspace.lissajousPhase = pi/2;
cfg.path.jointWorkspace.sweepRows = 7;
cfg.path.jointWorkspace.cornerRadiusDeg = 8;

% Timing law
% Basic options: 'linear', 'smoothstep', 'minjerk'.
% Path-aware options added in v7:
%   'curvature_slowdown'     : spends more time in high-curvature parts.
%   'jointvel_slowdown'      : spends more time where IK requires large dq/ds.
% These path-aware laws keep cfg.T_total fixed by redistributing progress s(t).
cfg.timing.type = 'minjerk';
cfg.timing.cycles = 1.0;
cfg.timing.pathGridN = 2000;
% How aggressively the timing law slows down around high-curvature regions.
% cfg.timing.curvatureGain = 1.0: mild, if 3.0: medium, if 6.0: strong
cfg.timing.curvatureGain = 6.0;
% means local speed is not allowed to fall below about x% of the nominal local speed-shape scale.
% 0.10: aggressive slowing allowed, 0.20: reasonable, 0.35: mild slowing
cfg.timing.minSpeedFrac = 0.05;

cfg.timing.jointMinSpeedFrac = 0.05;
cfg.timing.speedSmoothWindow = 41;

% Derivative estimation
cfg.deriv.method = 'gradient'; % 'sgolay' or 'gradient';
cfg.deriv.polyOrder = 3;
cfg.deriv.frameLength = 61;
cfg.deriv.plotRawVsSmooth = true;

% Cartesian error metrics
cfg.err.localWindowSamples = 80;

% Joint-space map settings
cfg.bgGridN = 241;
cfg.bgSigmaMinThresh = 5e-3;
cfg.bgCondThresh = 40;


% Workspace / same-mode cloud overlay settings
cfg.workspaceCloud.enabled = true;
cfg.workspaceCloud.gridN = 95;
cfg.workspaceCloud.useMpcJointBox = true;
cfg.workspaceCloud.sameModeOnly = true;
cfg.workspaceCloud.jacobianSafeOnly = true;
cfg.workspaceCloud.maxPlotPoints = 9000;
cfg.workspaceCloud.markerSize = 4;

% Start/reference phasing
% 'path_start' preserves the old behavior.
% 'home_leadin' prepends a smooth joint-space minimum-jerk move from qHome to
% the first IK solution of the selected path, then appends the drawing path.
cfg.startMode.type = 'path_start'; % exact uploaded trajectory already includes Cartesian homing
cfg.startMode.leadinTime = 0.0;

% Simulation initialization
% Keep this as 'path_start' with home_leadin: traj.qDes(1,:) will then be qHome.
% because the trajectory has now been pre-pended with the "lead-in from home" portion
% so the path start point is now home.
cfg.simInit.type = 'path_start';

% Motor models: nominal prediction/controller models vs real plant model
cfg.motorMPC.K = 1.69;
cfg.motorMPC.tau = 0.046;
cfg.motorMPC.Vsat = 2.0;
cfg.motorMPC.Kvec = [1.69, 1.69];
cfg.motorMPC.tauVec = [0.046, 0.046];
cfg.motorCtrl = cfg.motorMPC;
cfg.motorReal.K = cfg.motorMPC.K;
cfg.motorReal.tau = cfg.motorMPC.tau;
cfg.motorReal.Vsat = cfg.motorMPC.Vsat;
% have some model mismatch between nominal and real
cfg.motorReal.Kvec = [1.57, 1.54];
cfg.motorReal.tauVec = [0.040, 0.052];

% Feedforward
cfg.ff.enabled = true;
cfg.ff.useVelocity = true;
cfg.ff.useAcceleration = false;
cfg.ff.gain = 1.0;

% Optional plant nonlinearities and friction compensation
cfg.plantNL.enabled = true;
cfg.plantNL.inputDeadzoneV = 0.15;
cfg.plantNL.staticBreakawayV = 0.25;
cfg.plantNL.coulombV = 0.25;
cfg.plantNL.viscousVperRadps = 0.00;
cfg.plantNL.omegaStick = 2e-3;
cfg.plantNL.omegaSmooth = 5e-2;
cfg.plantNL.integrator = 'rk4';
cfg.fricComp.enabled = false;
cfg.fricComp.coulombV = 0.20;
cfg.fricComp.viscousVperRadps = 0.00;
cfg.fricComp.useReferenceVelocity = true;
cfg.fricComp.omegaSmooth = 5e-2;

% Quick comparison table for non-MPC controllers
cfg.study.runComparison = true;

% Controller settings
cfg.ctrl.type = 'mpc';
cfg.ctrl.k1 = 14.0;
cfg.ctrl.k2 = 0.49;
cfg.ctrl.Nbar = 14.0;
cfg.ctrl.Kp = 22.0;
cfg.ctrl.Kv = 0.49;
cfg.ctrl.Ki = 0.3;
cfg.ctrl.antiWindup = true;
cfg.ctrl.intLimit = 2.0;

% MPC settings
% Default mode: coarse-grid direct voltage MPC. TsMPC is both the solve/update
% period and the prediction sample time, so Np=10 gives a 100 ms horizon.
cfg.mpc.TsMPC = 0.010;
cfg.mpc.Np = 10;

% Optional true move-blocking mode. When enabled, the prediction grid is
% cfg.mpc.TsPred, while blockPattern defines how many prediction samples each
% unique voltage move is held. Example: TsPred=0.002 and 5*ones(1,10) gives
% 50 prediction samples over 100 ms but only 10 unique 2-axis voltage moves.
cfg.mpc.useMoveBlocking = true;
cfg.mpc.TsPred = cfg.Ts;
cfg.mpc.blockPattern = 5*ones(1,10);
% cost of 1 degree (0.01745 rad) of error is J = X [cost/rad^2] * (0.01745)^2 [rad^2]
cfg.mpc.Qq = diag([1600, 1600]);
% cost of 1 rad/s error
cfg.mpc.Qv = diag([0, 0]);
% cost of 1 volt usage is J = X [cost/v^2] * 1^2 [v^2]
cfg.mpc.Ru = diag([0.2, 0.2]);
% cost of voltage jump between MPC updates. If jump from -2V to 2V: J = x * 4^2 
cfg.mpc.Rdu = diag([2, 2]);
cfg.mpc.Vmin = -cfg.motorReal.Vsat*[1;1];
cfg.mpc.Vmax =  cfg.motorReal.Vsat*[1;1];
% constraint of voltage jump between MPC updates [V per MPC Update]
cfg.mpc.dVmax = [0.25; 0.25];
cfg.mpc.dVmin = -cfg.mpc.dVmax;
cfg.mpc.useJointBox = true;
cfg.mpc.qMinDeg = [-115; -75];
cfg.mpc.qMaxDeg = [  65;  75];
cfg.mpc.qMin = deg2rad(cfg.mpc.qMinDeg(:));
cfg.mpc.qMax = deg2rad(cfg.mpc.qMaxDeg(:));
cfg.mpc.useVelocityBox = true;
cfg.mpc.qdMax = [8.0; 8.0];
cfg.mpc.qdMin = -cfg.mpc.qdMax;
cfg.mpc.solverDisplay = 'off';
cfg.mpc.warmStart = true;
cfg.mpc.solverAlgorithm = 'active-set';

% Optional Jacobian-shaped task-space tracking cost. This keeps the QP linear
% by evaluating J at the reference configuration over the horizon:
% Qq_eff(k) = Qq + J(q_ref)'*W_E(k)*J(q_ref).
% Modes: 'isotropic' or 'tangent_normal'. For contouring, normal > tangential.
cfg.mpc.useJacobianCost = true;
cfg.mpc.jacobianCostMode = 'tangent_normal';
% cost / m2 units. x mm cartesian error costs "1 [cost]" if w is chosen 1/(x*1e-3)^2.
% so a way to think is w = 1/(e_acceptable[m])^2
cfg.mpc.wTaskIso = 1/(0.1e-3)^2;
cfg.mpc.wTaskTangential = 1/(2.0e-3)^2;
cfg.mpc.wTaskNormal     = 1/(0.2e-3)^2;%(1.0e-3)^2;
cfg.mpc.rtTargetMean_ms = 0.25*1e3*cfg.mpc.TsMPC;
cfg.mpc.rtTargetP99_ms  = 0.50*1e3*cfg.mpc.TsMPC;
cfg.mpc.rtTargetMax_ms  = 0.75*1e3*cfg.mpc.TsMPC;
cfg.mpc.rtHardLimit_ms  = 1e3*cfg.mpc.TsMPC;

% State estimation
cfg.estimator.type = 'observer';%'full_state' or 'observer';
cfg.estimator.Ld = [0.377631149593; 29.0843521538];    % for kalman sigma = 10.0
%cfg.estimator.Ld  = [0.0975925628141; 2.17944205616]; % for kalman sigma = 1.0
%cfg.estimator.Ld = [0.8498; 125.57];%[0.35; 12.0];

% Animation / playback
cfg.anim.enabled = true;
cfg.anim.useActualPath = true;
cfg.anim.maxFrames = 160;
cfg.anim.playbackSpeed = 3.0;
cfg.anim.realtimePlayback = true;
cfg.anim.showTrail = true;
cfg.anim.showDesiredPath = true;
cfg.anim.showActualPath = true;
cfg.anim.showWorkspaceCloud = true;
cfg.anim.workspaceCloudAlpha = 0.20;
cfg.anim.figureName = 'Pantograph path playback';
end
