function [qPrev, qdPrev, EPrev, TPrev, NPrev, qNow, ENow, idxNow] = slx_reference_preview_50(t, qTable, qdTable, ETable, TTable, NTable, TsTable)
%SLX_REFERENCE_PREVIEW_50 Fixed-size preview slicer for MATLAB Function block.
%#codegen
%
% Inputs are precomputed tables from slx_prepare_reference_tables:
%   qTable, qdTable, ETable, TTable, NTable are N x 2.
% Output matrices are 2 x 50. The horizon is samples k+1 ... k+50.
%
% For Simulink: put qTable etc. in Constant blocks or Simulink.Parameter values.

NpFull = 50;
Ntab = size(qTable,1);
idxNow = int32(round(t/TsTable) + 1);
if idxNow < 1
    idxNow = int32(1);
elseif idxNow > Ntab
    idxNow = int32(Ntab);
end

qPrev  = zeros(2,NpFull);
qdPrev = zeros(2,NpFull);
EPrev  = zeros(2,NpFull);
TPrev  = zeros(2,NpFull);
NPrev  = zeros(2,NpFull);

qNow = [qTable(idxNow,1); qTable(idxNow,2)];
ENow = [ETable(idxNow,1); ETable(idxNow,2)];

for i = 1:NpFull
    ii = double(idxNow) + i;
    if ii > Ntab
        ii = Ntab;
    end
    qPrev(:,i)  = [qTable(ii,1);  qTable(ii,2)];
    qdPrev(:,i) = [qdTable(ii,1); qdTable(ii,2)];
    EPrev(:,i)  = [ETable(ii,1);  ETable(ii,2)];
    TPrev(:,i)  = [TTable(ii,1);  TTable(ii,2)];
    NPrev(:,i)  = [NTable(ii,1);  NTable(ii,2)];
end
end
