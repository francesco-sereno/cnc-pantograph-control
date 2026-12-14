function [Mblk, moveIndex] = blocking_matrix(nu, blockPattern)
%BLOCKING_MATRIX Expands unique MPC moves to the full prediction grid.
%   Ufull = Mblk * Ublk
%
%   blockPattern = [b1 b2 ... bNc] means:
%     unique move 1 is used for b1 prediction samples,
%     unique move 2 is used for b2 prediction samples, etc.
%
%   Example, nu=2, blockPattern=[5 5 ... 5] with length 10:
%     NpFull = 50 prediction samples, Nc = 10 unique 2-axis voltage moves.

    blockPattern = blockPattern(:).';
    if isempty(blockPattern) || any(~isfinite(blockPattern)) || any(blockPattern < 1) || any(abs(blockPattern - round(blockPattern)) > 0)
        error('blockPattern must be a nonempty row/vector of positive integers.');
    end

    Nc = numel(blockPattern);
    NpFull = sum(blockPattern);
    moveIndex = zeros(NpFull,1);

    r0 = 1;
    for j = 1:Nc
        rows = r0:(r0 + blockPattern(j) - 1);
        moveIndex(rows) = j;
        r0 = r0 + blockPattern(j);
    end

    S = sparse(1:NpFull, moveIndex, 1, NpFull, Nc);
    Mblk = kron(S, speye(nu));
end
