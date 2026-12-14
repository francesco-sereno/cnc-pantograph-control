function [qDotRaw, qDdotRaw, qDot, qDdot, qSmooth] = estimate_joint_derivatives(q, Ts, deriv)
    qDotRaw = zeros(size(q));
    qDdotRaw = zeros(size(q));
    qDot = zeros(size(q));
    qDdot = zeros(size(q));
    qSmooth = q;

    for j = 1:size(q,2)
        qDotRaw(:,j) = gradient(q(:,j), Ts);
        qDdotRaw(:,j) = gradient(qDotRaw(:,j), Ts);
    end

    switch lower(deriv.method)
        case 'gradient'
            qDot = qDotRaw;
            qDdot = qDdotRaw;
            qSmooth = q;

        case 'sgolay'
            frame = deriv.frameLength;
            if mod(frame,2) == 0
                frame = frame + 1;
            end
            frame = min(frame, size(q,1) - mod(size(q,1)+1,2)); % largest odd <= N
            minFrame = deriv.polyOrder + 2;
            if mod(minFrame,2) == 0
                minFrame = minFrame + 1;
            end
            frame = max(frame, minFrame);

            if frame > size(q,1) || exist('sgolayfilt','file') ~= 2
                warning('Savitzky-Golay filtering unavailable or too few samples. Falling back to gradient derivatives.');
                qDot = qDotRaw;
                qDdot = qDdotRaw;
                qSmooth = q;
                return;
            end

            for j = 1:size(q,2)
                qSmooth(:,j) = sgolayfilt(q(:,j), deriv.polyOrder, frame);
                qDot(:,j) = gradient(qSmooth(:,j), Ts);
                qDdot(:,j) = gradient(qDot(:,j), Ts);
            end

        otherwise
            error('Unknown deriv.method: %s', deriv.method);
    end
end


