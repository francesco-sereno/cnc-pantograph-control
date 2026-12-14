function [ENow, qNow, idxNow] = slx_reference_now_fast(t, ETable, qTable, TsTable)
%SLX_REFERENCE_NOW_FAST Fast 2 ms current reference only, separate from MPC preview.
%#codegen
Ntab = size(ETable,1);
idxNow = int32(round(t/TsTable) + 1);
if idxNow < 1
    idxNow = int32(1);
elseif idxNow > Ntab
    idxNow = int32(Ntab);
end
ENow = [ETable(idxNow,1); ETable(idxNow,2)];
qNow = [qTable(idxNow,1); qTable(idxNow,2)];
end
