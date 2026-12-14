function plot_jointspace_overlay(jsMap, qDes, qAct, prm)
    bg = zeros(size(jsMap.valid));
    bg(jsMap.Jvalid & ~jsMap.nearSing) = 1;
    bg(jsMap.nearSing) = 2;

    imagesc(jsMap.thA_deg, jsMap.thB_deg, bg);
    axis xy; hold on; grid on;
    colormap(gca, [0 0 0; 1 1 1; 1 0 0]);
    clim([0 2]);

    try
        contour(jsMap.thA_deg, jsMap.thB_deg, jsMap.detJ, [0 0], ...
            'Color', [0.2 0.2 0.2], 'LineWidth', 1.0);
    catch
    end

    qd = rad2deg(qDes);
    qa = rad2deg(qAct);
    h1 = plot(qd(:,1), qd(:,2), 'b-', 'LineWidth', 2.0);
    h2 = plot(qa(:,1), qa(:,2), 'c--', 'LineWidth', 1.4);
    h3 = plot(qd(1,1), qd(1,2), 'go', 'MarkerSize', 8, 'LineWidth', 1.5);
    h4 = plot(qd(end,1), qd(end,2), 'ms', 'MarkerSize', 8, 'LineWidth', 1.5);

    xlim(prm.thetaA_lim_deg);
    ylim(prm.thetaB_lim_deg);
    xlabel('\theta_A [deg]'); ylabel('\theta_B [deg]');
    legend([h1 h2 h3 h4], {'q_d path','q_{actual} path','start','end'}, 'Location','best');
end



