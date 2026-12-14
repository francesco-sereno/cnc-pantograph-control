function [jacDes, jacAct] = jacobian_path_diagnostics(qDes, qAct, prm)
    jacDes = one_jacobian_path_diagnostics(qDes, prm);
    jacAct = one_jacobian_path_diagnostics(qAct, prm);
end


