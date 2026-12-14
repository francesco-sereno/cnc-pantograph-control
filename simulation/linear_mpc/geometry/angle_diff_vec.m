function dq = angle_diff_vec(q1, q2)
    dq = [wrapToPiLocal(q1(1)-q2(1)), wrapToPiLocal(q1(2)-q2(2))];
end

% ============================================================
% Helper: wrap to [-pi, pi]
% ============================================================
