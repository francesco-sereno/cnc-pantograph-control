function animate_pantograph_path(t, qDes, qAct, Edes, Eact, prm, anim, wsCloud)
    if nargin < 8
        wsCloud = [];
    end
    if anim.useActualPath
        qAnim = qAct;
        EAnim = Eact;
        animLabel = 'actual';
    else
        qAnim = qDes;
        EAnim = Edes;
        animLabel = 'desired';
    end

    N = size(qAnim,1);
    if N < 2
        return;
    end

    nFrames = min(anim.maxFrames, N);
    frameIdx = unique(round(linspace(1, N, nFrames)));
    nFrames = numel(frameIdx);

    f = figure('Name', anim.figureName, 'NumberTitle','off', 'Color','w', ...
               'Position', [100 80 1050 760]);
    ax = axes('Parent', f, 'Position', [0.07 0.13 0.70 0.82]);
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    xlabel(ax,'x [m]'); ylabel(ax,'y [m]');
    title(ax, sprintf('Pantograph playback: %s trajectory', animLabel));

    % Workspace-ish limits around the requested path plus anchors.
    allPts = [Edes; Eact; 0 0; prm.Bx 0];
    pad = 0.035;
    xlim(ax, [min(allPts(:,1))-pad, max(allPts(:,1))+pad]);
    ylim(ax, [min(allPts(:,2))-pad, max(allPts(:,2))+pad]);

    if isfield(anim,'showWorkspaceCloud') && anim.showWorkspaceCloud && ~isempty(wsCloud) && isfield(wsCloud,'Eplot') && ~isempty(wsCloud.Eplot)
        hCloud = scatter(ax, wsCloud.Eplot(:,1), wsCloud.Eplot(:,2), 4, '.', ...
            'DisplayName','same-mode safe workspace cloud');
        try
            hCloud.MarkerEdgeAlpha = anim.workspaceCloudAlpha;
        catch
        end
    end

    if anim.showDesiredPath
        plot(ax, Edes(:,1), Edes(:,2), '-', 'LineWidth', 1.3, 'DisplayName','desired path');
    end
    if anim.showActualPath
        plot(ax, Eact(:,1), Eact(:,2), '--', 'LineWidth', 1.2, 'DisplayName','actual path');
    end

    % Anchor points
    plot(ax, 0, 0, 'ks', 'MarkerFaceColor','k', 'MarkerSize',7, 'DisplayName','A anchor');
    plot(ax, prm.Bx, 0, 'ks', 'MarkerFaceColor','k', 'MarkerSize',7, 'DisplayName','B anchor');

    % Initial geometry handles
    g = pantograph_points_from_q(qAnim(frameIdx(1),:), prm);
    hLeft1  = plot(ax, [g.A(1) g.C(1)], [g.A(2) g.C(2)], '-', 'LineWidth', 3, 'DisplayName','left motor link');
    hLeft2  = plot(ax, [g.C(1) g.E(1)], [g.C(2) g.E(2)], '-', 'LineWidth', 3, 'DisplayName','left coupler');
    hRight1 = plot(ax, [g.B(1) g.D(1)], [g.B(2) g.D(2)], '-', 'LineWidth', 3, 'DisplayName','right motor link');
    hRight2 = plot(ax, [g.D(1) g.E(1)], [g.D(2) g.E(2)], '-', 'LineWidth', 3, 'DisplayName','right coupler');
    hJoints = plot(ax, [g.A(1) g.B(1) g.C(1) g.D(1) g.E(1)], ...
                       [g.A(2) g.B(2) g.C(2) g.D(2) g.E(2)], ...
                       'o', 'MarkerSize', 7, 'LineWidth', 1.4, 'DisplayName','joints');
    hTip = plot(ax, g.E(1), g.E(2), 'p', 'MarkerSize', 12, 'LineWidth', 1.7, 'DisplayName','end-effector tip');

    if anim.showTrail
        hTrail = animatedline(ax, 'LineWidth', 1.6, 'DisplayName','tip trail');
    else
        hTrail = [];
    end

    info = annotation(f, 'textbox', [0.80 0.55 0.18 0.32], ...
        'String','', 'FitBoxToText','off', 'BackgroundColor','w', ...
        'FontName','Consolas', 'FontSize',10);

    % Shared playback state. Nested callbacks access these variables directly.
    isPlaying = false;
    currentFrame = 1;

    hPlay = uicontrol('Parent', f, 'Style','togglebutton', 'String','Play', ...
        'Units','normalized', 'Position',[0.80 0.43 0.08 0.05], ...
        'Callback', @(src,~) playPauseAnimation(src));

    uicontrol('Parent', f, 'Style','pushbutton', 'String','Reset', ...
        'Units','normalized', 'Position',[0.90 0.43 0.08 0.05], ...
        'Callback', @(~,~) resetAnimation());

    sld = uicontrol('Parent', f, 'Style','slider', ...
        'Units','normalized', 'Position',[0.12 0.045 0.62 0.035], ...
        'Min',1, 'Max',nFrames, 'Value',1, ...
        'SliderStep',[1/max(1,nFrames-1), 10/max(1,nFrames-1)], ...
        'Callback', @(src,~) sliderMoved(src));

    legend(ax,'Location','bestoutside');
    drawFrame(frameIdx(1), true);

    function sliderMoved(src)
        isPlaying = false;
        if ishandle(hPlay)
            hPlay.Value = 0;
            hPlay.String = 'Play';
        end
        currentFrame = max(1, min(nFrames, round(src.Value)));
        drawFrame(frameIdx(currentFrame), true);
        drawnow;
    end

    function playPauseAnimation(src)
        isPlaying = logical(src.Value);
        if isPlaying
            src.String = 'Pause';
        else
            src.String = 'Play';
            return;
        end

        % Continue from current slider location, not necessarily from frame 1.
        currentFrame = max(1, min(nFrames, round(sld.Value)));

        % If already at the end, play again from the beginning.
        if currentFrame >= nFrames
            currentFrame = 1;
            sld.Value = 1;
            drawFrame(frameIdx(1), true);
            drawnow;
        end

        while isPlaying && ishandle(f) && currentFrame <= nFrames
            k = frameIdx(currentFrame);
            drawFrame(k, currentFrame == 1);
            sld.Value = currentFrame;
            drawnow limitrate;

            if currentFrame >= nFrames
                break;
            end

            if isfield(anim,'realtimePlayback') && anim.realtimePlayback
                dtFrame = t(frameIdx(currentFrame+1)) - t(frameIdx(currentFrame));
                pauseTime = dtFrame / max(anim.playbackSpeed, eps);
            else
                pauseTime = 0.01 / max(anim.playbackSpeed, eps);
            end

            pause(max(0.0005, pauseTime));
            currentFrame = currentFrame + 1;
        end

        if ishandle(hPlay)
            hPlay.Value = 0;
            hPlay.String = 'Play';
        end
        isPlaying = false;
    end

    function resetAnimation()
        isPlaying = false;
        currentFrame = 1;
        if ishandle(hPlay)
            hPlay.Value = 0;
            hPlay.String = 'Play';
        end
        if ishandle(sld)
            sld.Value = 1;
        end
        drawFrame(frameIdx(1), true);
        drawnow;
    end

    function drawFrame(k, resetTrail)
        if resetTrail && ~isempty(hTrail)
            clearpoints(hTrail);
            % When using the slider, show trail only up to the current sampled frame,
            % not every raw simulation sample. This avoids reset/slider glitches and is lighter.
            idxFrame = find(frameIdx <= k, 1, 'last');
            if isempty(idxFrame), idxFrame = 1; end
            idxPast = frameIdx(1:idxFrame);
            addpoints(hTrail, EAnim(idxPast,1), EAnim(idxPast,2));
        end

        gg = pantograph_points_from_q(qAnim(k,:), prm);

        set(hLeft1,  'XData',[gg.A(1) gg.C(1)], 'YData',[gg.A(2) gg.C(2)]);
        set(hLeft2,  'XData',[gg.C(1) gg.E(1)], 'YData',[gg.C(2) gg.E(2)]);
        set(hRight1, 'XData',[gg.B(1) gg.D(1)], 'YData',[gg.B(2) gg.D(2)]);
        set(hRight2, 'XData',[gg.D(1) gg.E(1)], 'YData',[gg.D(2) gg.E(2)]);
        set(hJoints, 'XData',[gg.A(1) gg.B(1) gg.C(1) gg.D(1) gg.E(1)], ...
                     'YData',[gg.A(2) gg.B(2) gg.C(2) gg.D(2) gg.E(2)]);
        set(hTip, 'XData',gg.E(1), 'YData',gg.E(2));
        if ~isempty(hTrail) && ~resetTrail
            addpoints(hTrail, gg.E(1), gg.E(2));
        end

        qDeg = rad2deg(qAnim(k,:));
        info.String = sprintf(['frame:  %d / %d\n', ...
                               'sample: %d / %d\n', ...
                               'time:   %7.3f s\n', ...
                               'theta_A:%+8.2f deg\n', ...
                               'theta_B:%+8.2f deg\n', ...
                               'E_x:    %+8.4f m\n', ...
                               'E_y:    %+8.4f m\n'], ...
                               currentFrame, nFrames, k, N, t(k), qDeg(1), qDeg(2), gg.E(1), gg.E(2));
    end
end


