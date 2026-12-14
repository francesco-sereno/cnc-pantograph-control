function make_tux_comparison()
%MAKE_TUX_COMPARISON Plot the measured AMPC drawing and full-record RMS.
[s,t] = reproduce_tracking();
tables = [5 7 8 10];
[found,ix] = ismember(tables,s.ReportTable);
assert(all(found) && all(s.Trajectory(ix)=="Tux"));
p = t(ix(4));
draw = p.time_s >= 2 & p.time_s <= s.LastChange_s(ix(4));
xy = p.measured_mm(:,draw);
rmsValues = s.RMS_mm(ix);
ink = [27 46 72]/255;
colors = [181 81 27; 115 79 174; 30 100 183; 0 128 111]/255;
f = figure('Visible','off','Color','white','Position',[40 40 1120 460]);
cleanup = onCleanup(@() close(f));
layout = tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
a = nexttile(layout);
plot(a,xy(1,:),xy(2,:),'Color',colors(4,:),'LineWidth',1.8);
axis(a,'equal'); axis(a,'padded');
title(a,'Tux  /  Measured AMPC path');
xlabel(a,'X (mm)'); ylabel(a,'Y (mm)');
grid(a,'on');
b = nexttile(layout);
bars = barh(b,1:4,rmsValues,0.56,'FaceColor','flat','EdgeColor','none');
bars.CData = colors;
set(b,'YDir','reverse','YTick',1:4,'YTickLabel',{'LQR','LQI','MPC','AMPC'}, ...
    'XTick',0:0.5:2.5,'XLim',[0 2.55],'YLim',[0.45 4.55],'XGrid','on');
text(b,rmsValues(:)+0.045,(1:4)',compose('%.3f',rmsValues(:)), ...
    'FontName','Arial','FontSize',14,'FontWeight','bold','Color',ink);
title(b,'Tux  /  Full-record tracking error');
xlabel(b,'Cartesian RMS error (mm)');
for ax = [a b]
    set(ax,'FontName','Arial','FontSize',14,'XColor',ink,'YColor',ink, ...
        'Color','white','Box','off','TickDir','out','GridAlpha',0.12);
    ax.Title.Color = ink;
end
out = fullfile(fileparts(fileparts(mfilename('fullpath'))),'results','figures');
if ~isfolder(out), mkdir(out); end
exportgraphics(f,fullfile(out,'tux-comparison.png'),'Resolution',150,'BackgroundColor','white');
end
