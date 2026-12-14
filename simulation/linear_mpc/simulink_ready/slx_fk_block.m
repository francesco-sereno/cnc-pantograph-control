function [E, valid] = slx_fk_block(theta, Lb, Bx, assemblyUpper)
%SLX_FK_BLOCK Simulink-friendly FK block for path overlay logging.
%#codegen
qA = theta(1); qB = theta(2);
A = [0;0]; B = [Bx;0];
C = A + Lb*[cos(qA); sin(qA)];
D = [Bx - Lb*sin(qB); Lb*cos(qB)];
mid = 0.5*(C+D);
r = D-C;
d = hypot(r(1),r(2));
valid = 1;
if d < 1e-12 || d > 2*Lb
    E = [0;0]; valid = 0; return;
end
h = sqrt(max(Lb^2 - (d/2)^2,0));
n = [-r(2); r(1)]/d;
E1 = mid + h*n;
E2 = mid - h*n;
if assemblyUpper ~= 0
    if E1(2) >= E2(2), E = E1; else, E = E2; end
else
    if E1(2) < E2(2), E = E1; else, E = E2; end
end
end
