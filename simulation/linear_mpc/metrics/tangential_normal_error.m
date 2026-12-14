function [tHat, nHat, eT, eN] = tangential_normal_error(Edes, Eact, Ts)
    dE = zeros(size(Edes));
    for j = 1:2
        dE(:,j) = gradient(Edes(:,j), Ts);
    end
    speed = vecnorm(dE, 2, 2);
    tHat = zeros(size(Edes));
    good = speed > 1e-9;
    tHat(good,:) = dE(good,:) ./ speed(good);

    % Fill zero-speed endpoints with nearest valid tangent.
    idxGood = find(good);
    if isempty(idxGood)
        tHat(:,1) = 1;
        tHat(:,2) = 0;
    else
        for k = 1:size(Edes,1)
            if ~good(k)
                [~,ii] = min(abs(idxGood-k));
                tHat(k,:) = tHat(idxGood(ii),:);
            end
        end
    end

    nHat = [-tHat(:,2), tHat(:,1)];
    e = Edes - Eact;
    eT = sum(e .* tHat, 2);
    eN = sum(e .* nHat, 2);
end


