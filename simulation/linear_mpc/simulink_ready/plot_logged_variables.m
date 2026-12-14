figure;
hold on;
grid on;
axis equal;

plot(out.EdesLog(1,:), out.EdesLog(2,:), 'LineWidth', 2);
plot(out.EactLog(:,1), out.EactLog(:,2), 'LineWidth', 2);

xlabel('E_x [m]');
ylabel('E_y [m]');
legend('Desired','Actual');
title('Cartesian Path Tracking');

figure;
plot(out.solveTimeMs);
grid on;
ylabel('Solve time [ms]');
xlabel('MPC update');