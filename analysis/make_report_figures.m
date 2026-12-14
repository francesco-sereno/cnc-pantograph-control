function make_report_figures()
%MAKE_REPORT_FIGURES Regenerate the documentation plots from the measured data.
% Run setup first. Output goes to results/figures for review.
root = fileparts(fileparts(mfilename('fullpath')));
out = fullfile(root,'results','figures');
if ~isfolder(out), mkdir(out); end
[s,t] = reproduce_tracking();
navy = [27 46 72]/255;
colors = [181 81 27; 115 79 174; 30 100 183; 0 128 111]/255;
ids = [4 6 8 9];
names = {'LQR','LQI','Linear MPC','Adaptive MPC'};
f = figure('Visible','off','Color','white','Position',[40 40 1120 460]);
cleanup = onCleanup(@() close(f));
tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
nexttile
p = t(s.ReportTable==4);
plot(p.measured_mm(1,:),p.measured_mm(2,:),'Color',colors(1,:),'LineWidth',2);
hold on
plot(p.reference_mm(1,:),p.reference_mm(2,:),'--','Color',navy,'LineWidth',1.25);
axis equal tight
xlabel('X (mm)'); ylabel('Y (mm)');
title('Peace  /  LQR tracking');
legend('Measured','Reference','Location','southoutside','Orientation','horizontal');
nexttile
hold on
for k = [1 2 4]
    p = t(s.ReportTable==ids(k));
    plot(p.time_s,p.error_mm,'Color',colors(k,:),'LineWidth',1.15);
end
xlabel('Time (s)'); ylabel('Cartesian error (mm)');
title('Peace  /  Distance to the reference');
legend(names([1 2 4]),'Location','southoutside','Orientation','horizontal');
xlim([0 45]); ylim([0 2.8]);
publishFigure(f,out,'peace',navy);
clf(f)
f.Position(4) = 610;
tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
predictive = [8 10];
for row = 1:2
    nexttile
    hold on
    order = [3 4];
    if row==2, order = [4 3]; end % Keep the smaller voltage trace visible.
    for k = order
        p = t(s.ReportTable==predictive(k-2));
        if row==1, y=p.error_mm; else, y=p.voltage_V(1,:); end
        plot(p.time_s,y,'Color',colors(k,:),'LineWidth',1.15);
    end
    xlim([0 39]);
    if row==1
        title('Tux  /  Cartesian tracking error'); ylabel('Error (mm)');
        legend(names(3:4),'Location','northeast','Orientation','horizontal');
    else
        title('Tux  /  Motor A command'); ylabel('Voltage (V)'); xlabel('Time (s)');
    end
    xline(s.LastChange_s(s.ReportTable==8),'--','Color',navy,'HandleVisibility','off');
end
publishFigure(f,out,'tux',navy);
clf(f)
f.Position(4)=370;
% Match the speed channel, preprocessing and window in Time_validation.m.
raw = load(fullfile(root,'data','identification','square_motor0_17-Apr-2026_11-09-57.mat'),'data');
d = raw.data;
idx = d(1,:)>=6.03 & d(1,:)<=10.36;
time = d(1,idx)'; time = time-time(1);
speed = gradient(smoothdata(-d(4,idx)','sgolay',71),d(1,2)-d(1,1));
plant = ss(-1/0.0456,1.696/0.0456,1,0,'InputDelay',0.00144);
prediction = lsim(plant,d(2,idx)',time,speed(1));
fprintf('Motor 0 speed RMSE %.8f rad/s\n',sqrt(mean((speed-prediction).^2)));
ax = axes(f);
plot(ax,time,speed,'Color',navy,'LineWidth',1.8);
hold(ax,'on')
plot(ax,time,prediction,'--','Color',colors(3,:),'LineWidth',1.6);
xlim([0 time(end)]); xlabel('Time from window start (s)'); ylabel('Speed (rad/s)');
title('Motor 0  /  Square-wave validation');
legend('Encoder-derived speed','First-order model with delay','Location','southoutside','Orientation','horizontal');
publishFigure(f,out,'motor',navy);
end

function publishFigure(f,out,name,ink)
for ax = findall(f,'Type','axes')'
    set(ax,'FontName','Arial','FontSize',13,'XColor',ink,'YColor',ink, ...
        'Color','white','Box','off','TickDir','out','GridAlpha',0.12);
    ax.Title.Color=ink;
    grid(ax,'on');
end
set(findall(f,'Type','legend'),'Box','off','TextColor',ink,'FontSize',12);
exportgraphics(f,fullfile(out,[name '.png']),'Resolution',150,'BackgroundColor','white');
end
