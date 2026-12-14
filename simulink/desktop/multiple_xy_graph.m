function multiple_xy_graph(block)
%MULTIPLE_XY_GRAPH Desktop-only display adapter for the archived XY sink.
% Buffer coordinates per instance and render once at the end of the run.
block.NumDialogPrms = 2;
block.NumInputPorts = 1;
block.NumOutputPorts = 0;
block.InputPort(1).Dimensions = 2*block.DialogPrm(1).Data;
block.InputPort(1).DirectFeedthrough = true;
block.SampleTimes = [-1 0];
block.RegBlockMethod('Start',@initialize);
block.RegBlockMethod('Outputs',@record);
block.RegBlockMethod('Terminate',@finish);
end

function initialize(block)
fig = figure('Name','Desktop MPC trajectories','NumberTitle','off');
ax = axes(fig);
axis(ax,block.DialogPrm(2).Data);
axis(ax,'equal');
grid(ax,'on');
hold(ax,'on');
for i = 1:block.DialogPrm(1).Data
    traces(i) = animatedline(ax,'Color',ax.ColorOrder(1+mod(i-1,7),:)); %#ok<AGROW>
end
setappdata(groot,key(block),traces);
end

function record(block)
traces = getappdata(groot,key(block));
xy = block.InputPort(1).Data;
for i = 1:numel(traces)
    if isgraphics(traces(i))
        addpoints(traces(i),xy(2*i-1),xy(2*i));
    end
end
end

function finish(block)
if isappdata(groot,key(block)), rmappdata(groot,key(block)); end
drawnow
end

function name = key(block)
name = matlab.lang.makeValidName(sprintf('cncXY_%.16g',block.BlockHandle));
end
