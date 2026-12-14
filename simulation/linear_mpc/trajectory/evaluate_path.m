function [E, geom] = evaluate_path(path, s, prm)
    switch lower(path.type)
        case 'circle'
            phase = 2*pi*s;
            E = path.circle.center + path.circle.radius*[cos(phase), sin(phase)];
            geom = struct('samples', E, 'closed', true, 'name', 'circle');

        case 'line'
            ss = max(0, min(s, 1));
            E = path.line.p0 + ss.*(path.line.p1 - path.line.p0);
            geom = struct('samples', [path.line.p0; path.line.p1], 'closed', false, 'name', 'line');

        case 'polyline'
            pts = path.polyline.points;
            E = eval_polyline_by_arclength(pts, s, path.closed);
            geom = struct('samples', pts, 'closed', path.closed, 'name', 'polyline');

        case 'rounded_rectangle'
            pts = make_rounded_rectangle_points(path.roundedRect);
            E = eval_polyline_by_arclength(pts, s, true);
            geom = struct('samples', pts, 'closed', true, 'name', 'rounded_rectangle');

        case 'figure8'
            pts = make_figure8_points(path.figure8);
            E = eval_polyline_by_arclength(pts, s, true);
            geom = struct('samples', pts, 'closed', true, 'name', 'figure8');

        case 'sine_ribbon'
            pts = make_sine_ribbon_points(path.sineRibbon);
            E = eval_polyline_by_arclength(pts, s, false);
            geom = struct('samples', pts, 'closed', false, 'name', 'sine_ribbon');

        case 'marta'
            pts = make_marta_points(path.marta);
            E = eval_polyline_by_arclength(pts, s, false);
            geom = struct('samples', pts, 'closed', false, 'name', 'MARTA');

        case 'emre'
            pts = make_emre_points(path.emre);
            E = eval_polyline_by_arclength(pts, s, false);
            geom = struct('samples', pts, 'closed', false, 'name', 'emre');

        case 'seko'
            pts = make_seko_points(path.seko);
            E = eval_polyline_by_arclength(pts, s, false);
            geom = struct('samples', pts, 'closed', false, 'name', 'seko');

        case {'polimi_logo','polimi'}
            if exist('make_polimi_logo_points','file') ~= 2
                error('Optional POLIMI logo helper and path data are outside this distribution.');
            end
            pts = make_polimi_logo_points(path.polimiLogo, prm);
            E = eval_polyline_by_arclength(pts, s, false);
            geom = struct('samples', pts, 'closed', false, 'name', 'Polimi logo');

        case {'workspace_lissajous','workspace_sweep','workspace_perimeter','workspace_clover', ...
              'joint_lissajous','joint_sweep','joint_perimeter','joint_clover'}
            if nargin < 3 || isempty(prm)
                error('Joint-workspace-generated path type requires prm as third input.');
            end
            [pts, qPts] = make_joint_workspace_path_points(path.jointWorkspace, prm, path.type);
            isClosed = any(strcmpi(path.type, {'workspace_lissajous','workspace_perimeter','workspace_clover', ...
                                               'joint_lissajous','joint_perimeter','joint_clover'}));
            E = eval_polyline_by_arclength(pts, s, isClosed);
            geom = struct('samples', pts, 'qSamples', qPts, 'closed', isClosed, 'name', path.type);

        otherwise
            error('Unknown path.type: %s', path.type);
    end
end
