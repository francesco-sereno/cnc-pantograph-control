function cls = assignPriorityClass(row)
    usableBase = row.fkValid && row.assemblyMatch && row.inJointLimits;

    if ~usableBase
        cls = 0;
        return;
    end

    if row.jacobianSafe && row.sameMode
        cls = 4;
    elseif row.jacobianSafe && ~row.sameMode
        cls = 3;
    elseif ~row.jacobianSafe && row.sameMode
        cls = 2;
    else
        cls = 1;
    end
end

% ============================================================
% Helper: empty candidate row
% ============================================================
