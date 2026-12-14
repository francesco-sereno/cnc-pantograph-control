function [u, status, solveTimeMs, buildTimeMs, qpIters, maxConstrViolation] = slx_mpc_blocked_quadprog_50x10_desktop( ...
    xhat, qPrev, qdPrev, EPrev, TPrev, NPrev, uPrev, ...
    Kvec, tauVec, Lb, Bx, assemblyUpper, ...
    qMin, qMax, qdMin, qdMax, Vmin, Vmax, dVmin, dVmax, ...
    QqDiag, QvDiag, RuDiag, RduDiag, wTangential, wNormal, ...
    useJacobianCost, useJointBox, useVelocityBox, resetWarmStart)
%SLX_MPC_BLOCKED_QUADPROG_50X10_DESKTOP Desktop Simulink MPC block.
%
% Fixed-size design:
%   TsPred = 0.002 s
%   NpFull = 50 prediction samples
%   Nc = 10 blocked moves
%   blockPattern = [5 5 5 5 5 5 5 5 5 5]
%   nx = 4, nu = 2
%
% This is intended for desktop Simulink validation. It uses quadprog and tic/toc,
% therefore it is NOT the final QUARC/code-generation solver. It deliberately
% keeps the prediction model linear/nominal; any nonlinear plant mismatch belongs
% in the Simulink plant/hardware, not in this MPC prediction.
%
% Outputs:
%   u                   first voltage vector [2x1]
%   status              quadprog exitflag
%   solveTimeMs          measured quadprog time
%   buildTimeMs          measured matrix/cost/constraint assembly time
%   qpIters              solver iterations if available, else -1
%   maxConstrViolation   max(Aineq*z-bineq, lb-z, z-ub), positive means violation

%#codegen
coder.extrinsic('quadprog','optimoptions','tic','toc');

TsPred = 0.002;
NpFull = 50;
Nc = 10;
nu = 2;
nx = 4;
blockPattern = [5 5 5 5 5 5 5 5 5 5];

u = zeros(2,1);
status = -999;
solveTimeMs = 0;
buildTimeMs = 0;
qpIters = -1;
maxConstrViolation = 0;

persistent Sx SuFull Mblk Su Cqbar Cvbar Ddu Uwarm cacheKey
persistent Cq Cv eyeDecision cacheInitialized

if isempty(cacheInitialized)
    cacheInitialized = false;

    Cq = [1 0 0 0; 0 0 1 0];
    Cv = [0 1 0 0; 0 0 0 1];

    Sx     = zeros(nx*NpFull, nx);
    SuFull = zeros(nx*NpFull, nu*NpFull);
    Mblk   = zeros(nu*NpFull, nu*Nc);
    Su     = zeros(nx*NpFull, nu*Nc);

    Cqbar  = zeros(2*NpFull, nx*NpFull);
    Cvbar  = zeros(2*NpFull, nx*NpFull);
    Ddu    = zeros(nu*Nc, nu*Nc);

    Uwarm  = zeros(nu*Nc,1);
    cacheKey = zeros(5,1);

    eyeDecision = eye(nu*Nc);
end

if isempty(Cq)
    Cq = [1 0 0 0; 0 0 1 0];
    Cv = [0 1 0 0; 0 0 0 1];
    eyeDecision = eye(nu*Nc);

    cacheKey = zeros(5,1); % [K1; K2; tau1; tau2; TsPred]
    Uwarm = zeros(nu*Nc, 1);
end

key = [Kvec(:); tauVec(:); TsPred];

if ~cacheInitialized
    needRebuild = true;
else
    needRebuild = any(abs(cacheKey-key) > 1e-12) || isempty(Su);
end

%needRebuild = isempty(cacheKey) || any(abs(cacheKey-key) > 1e-12) || isempty(Su);

bt0 = tic;

if needRebuild
    [Ad,Bd] = local_discretize_two_motor(Kvec, tauVec, TsPred);
    [Sx,SuFull] = local_prediction_matrices(Ad,Bd,NpFull);
    Mblk = local_blocking_matrix(nu, blockPattern);
    Su = SuFull*Mblk;

    Cqbar = kron(eye(NpFull), Cq);
    Cvbar = kron(eye(NpFull), Cv);
    Ddu = local_delta_matrix(nu,Nc);

    cacheKey = key;
    cacheInitialized = true;
    Uwarm = zeros(nu*Nc,1);
end

if isempty(Uwarm) || resetWarmStart ~= 0
    Uwarm = zeros(nu*Nc,1);
end

Qq = diag(QqDiag(:));
Qv = diag(QvDiag(:));
Ru = diag(RuDiag(:));
Rdu = diag(RduDiag(:));
Qvbar = kron(eye(NpFull), Qv);
Rdubar = kron(eye(Nc), Rdu);
Rufull = kron(eye(NpFull), Ru);
RuDecision = Mblk.'*Rufull*Mblk;

if useJacobianCost ~= 0
    Qqbar = zeros(2*NpFull,2*NpFull);
    for k = 1:NpFull
        qk = qPrev(:,k);
        J = local_numeric_jacobian(qk(1), qk(2), Lb, Bx, assemblyUpper);
        tk = TPrev(:,k); nk = NPrev(:,k);
        Wcart = wTangential*(tk*tk.') + wNormal*(nk*nk.');
        Qeff = Qq + J.'*Wcart*J;
        ii = 2*k-1:2*k;
        Qqbar(ii,ii) = Qeff;
    end
else
    Qqbar = kron(eye(NpFull), Qq);
end

qH = reshape(qPrev, [], 1);
qdH = reshape(qdPrev, [], 1);
X0 = Sx*xhat;
eQ0 = Cqbar*X0 - qH;
eV0 = Cvbar*X0 - qdH;

H = 2*(Su.'*Cqbar.'*Qqbar*Cqbar*Su + Su.'*Cvbar.'*Qvbar*Cvbar*Su + RuDecision + Ddu.'*Rdubar*Ddu);
H = 0.5*(H+H.') + 1e-9*eyeDecision;
f = 2*(Su.'*Cqbar.'*Qqbar*eQ0 + Su.'*Cvbar.'*Qvbar*eV0);

duOffset = zeros(nu*Nc,1);
duOffset(1:nu) = -uPrev(:);
f = f + 2*Ddu.'*Rdubar*duOffset;

Aineq = [Ddu; -Ddu];
bineq = [repmat(dVmax(:),Nc,1) - duOffset; -repmat(dVmin(:),Nc,1) + duOffset];

if useJointBox ~= 0
    Aq = Cqbar*Su;
    bqMax = repmat(qMax(:),NpFull,1) - Cqbar*Sx*xhat;
    bqMin = -repmat(qMin(:),NpFull,1) + Cqbar*Sx*xhat;
    Aineq = [Aineq; Aq; -Aq];
    bineq = [bineq; bqMax; bqMin];
end

if useVelocityBox ~= 0
    Av = Cvbar*Su;
    bvMax = repmat(qdMax(:),NpFull,1) - Cvbar*Sx*xhat;
    bvMin = -repmat(qdMin(:),NpFull,1) + Cvbar*Sx*xhat;
    Aineq = [Aineq; Av; -Av];
    bineq = [bineq; bvMax; bvMin];
end

lb = repmat(Vmin(:),Nc,1);
ub = repmat(Vmax(:),Nc,1);
buildTimeMs = 1000*toc(bt0);

% Declare extrinsic outputs with fixed types for simulation.
z = zeros(nu*Nc,1);
exitflag = -999;
output = struct('iterations',-1);
opts = optimoptions('quadprog','Display','off','Algorithm','active-set');

st0 = tic;
[z,~,exitflag,output] = quadprog(H,f,Aineq,bineq,[],[],lb,ub,Uwarm,opts);
solveTimeMs = 1000*toc(st0);

if isempty(z)
    z = Uwarm;
    exitflag = -998;
end

status = exitflag;
if isfield(output,'iterations')
    qpIters = output.iterations;
else
    qpIters = -1;
end

Uwarm = z;
u = z(1:2);

v1 = Aineq*z - bineq;
v2 = lb - z;
v3 = z - ub;
maxConstrViolation = max([0; v1(:); v2(:); v3(:)]);
end

function [Ad,Bd] = local_discretize_two_motor(Kvec,tauVec,Ts)
Ad = zeros(4,4); Bd = zeros(4,2);
for j = 1:2
    K = Kvec(j); tau = tauVec(j);
    a = exp(-Ts/tau);
    if j == 1
        rows = [1 2]; col = 1;
    else
        rows = [3 4]; col = 2;
    end
    Ad(rows,rows) = [1, tau*(1-a); 0, a];
    Bd(rows,col) = [K*(Ts - tau*(1-a)); K*(1-a)];
end
end

function [Sx,Su] = local_prediction_matrices(A,B,Np)
nx = size(A,1); nu = size(B,2);
Sx = zeros(nx*Np,nx);
Su = zeros(nx*Np,nu*Np);
Apow = eye(nx);
for i = 1:Np
    Apow = A*Apow;
    Sx((i-1)*nx+1:i*nx,:) = Apow;
    for j = 1:i
        Su((i-1)*nx+1:i*nx,(j-1)*nu+1:j*nu) = A^(i-j)*B;
    end
end
end

function M = local_blocking_matrix(nu, blockPattern)
Np = sum(blockPattern); Nc = numel(blockPattern);
M = zeros(nu*Np, nu*Nc);
rowBlock = 0;
for c = 1:Nc
    for r = 1:blockPattern(c)
        rowBlock = rowBlock + 1;
        rr = (rowBlock-1)*nu + (1:nu);
        cc = (c-1)*nu + (1:nu);
        M(rr,cc) = eye(nu);
    end
end
end

function D = local_delta_matrix(nu,N)
D = eye(nu*N);
for k = 2:N
    rows = (k-1)*nu + (1:nu);
    colsPrev = (k-2)*nu + (1:nu);
    D(rows,colsPrev) = -eye(nu);
end
end

function J = local_numeric_jacobian(qA,qB,Lb,Bx,assemblyUpper)
h = 1e-6;
E0 = local_fk(qA,qB,Lb,Bx,assemblyUpper);
EA = local_fk(qA+h,qB,Lb,Bx,assemblyUpper);
EB = local_fk(qA,qB+h,Lb,Bx,assemblyUpper);
J = [(EA-E0)/h, (EB-E0)/h];
end

function E = local_fk(qA,qB,Lb,Bx,assemblyUpper)
A = [0;0]; B = [Bx;0];
C = A + Lb*[cos(qA); sin(qA)];
D = [Bx - Lb*sin(qB); Lb*cos(qB)];
mid = 0.5*(C+D);
r = D-C;
d = hypot(r(1),r(2));
if d < 1e-12 || d > 2*Lb
    E = [NaN;NaN]; return;
end
nh = sqrt(max(Lb^2 - (d/2)^2,0));
n = [-r(2); r(1)]/d;
E1 = mid + nh*n;
E2 = mid - nh*n;
if assemblyUpper ~= 0
    if E1(2) >= E2(2), E = E1; else, E = E2; end
else
    if E1(2) < E2(2), E = E1; else, E = E2; end
end
end
