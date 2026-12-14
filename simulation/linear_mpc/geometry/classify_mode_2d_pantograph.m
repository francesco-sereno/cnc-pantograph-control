function mode = classify_mode_2d_pantograph(thetaA, thetaB, Lb, Bx, assemblyChoice)
%CLASSIFY_MODE_2D_PANTOGRAPH Classify FK assembly/mode signs for the pantograph.
% Signs are geometric and used only for branch-continuity logic:
%   sF : selected E is above/below the CD line
%   sL : E is left/right side of directed AC link
%   sR : E is left/right side of directed BD link

mode = struct('valid',false,'sF',NaN,'sL',NaN,'sR',NaN, ...
              'E',[NaN NaN],'C',[NaN NaN],'D',[NaN NaN]);
[g, ok] = fk_2d_pantograph(thetaA, thetaB, Lb, Bx);
if ~ok
    return;
end

switch lower(assemblyChoice)
    case 'upper'
        E = g.E_upper;
    case 'lower'
        E = g.E_lower;
    otherwise
        error('assemblyChoice must be ''upper'' or ''lower''.');
end

A = g.A; B = g.B; C = g.C; D = g.D;
mode.valid = all(isfinite(E));
if ~mode.valid
    return;
end
mode.E = E; mode.C = C; mode.D = D;
mode.sF = sign2d_local(D-C, E-C);
mode.sL = sign2d_local(C-A, E-A);
mode.sR = sign2d_local(D-B, E-B);
end

function s = sign2d_local(u, v)
z = u(1)*v(2) - u(2)*v(1);
if z >= 0
    s = 1;
else
    s = -1;
end
end
