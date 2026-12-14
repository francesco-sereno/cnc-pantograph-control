function actDiag = actuator_diagnostics(V, motor, mpc, Ts)
    dV = diff(V,1,1);
    actDiag.dV_sample = dV;
    actDiag.dV_per_s = dV/Ts;
    actDiag.maxAbsDV_sample = max(abs(dV),[],1,'omitnan');
    actDiag.maxAbsDV_per_s = max(abs(dV/Ts),[],1,'omitnan');
    if isfield(mpc,'dVmax')
        lim = mpc.dVmax(:).';
        actDiag.dVHitFrac = mean(abs(dV) >= (lim - 1e-9),1,'omitnan');
    else
        actDiag.dVHitFrac = [NaN NaN];
    end
    actDiag.voltageUsageMax = max(abs(V),[],1,'omitnan') / motor.Vsat;
    actDiag.voltageSatFrac = mean(abs(V) >= (motor.Vsat - 1e-9),1,'omitnan');
end


