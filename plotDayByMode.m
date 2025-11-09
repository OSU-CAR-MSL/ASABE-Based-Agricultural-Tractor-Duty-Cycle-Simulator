function plotDayByMode(t, y, modeVec, colors, yLabel, titleStr, showLegend)
%PLOTDAYBYMODE Plot a signal y(t) with continuous colored segments by mode.
%
% modeVec: 1=idle, 2=transport, 3=field
% colors:  3x3 matrix of RGB rows

if nargin < 7
    showLegend = false;
end

idx_start = [1; find(diff(modeVec)~=0)+1];
idx_end   = [idx_start(2:end)-1; numel(modeVec)];

hold on;
for k = 1:numel(idx_start)
    i0 = idx_start(k);
    i1 = idx_end(k);
    c  = colors(modeVec(i0),:);
    plot(t(i0:i1), y(i0:i1), 'LineWidth',1.2, ...
        'Color',c, 'HandleVisibility','off');
end

% connectors between segments
for k = 1:numel(idx_end)-1
    i1 = idx_end(k);
    i2 = idx_start(k+1);
    c_next = colors(modeVec(i2),:);
    plot(t([i1 i2]), y([i1 i2]), '-', 'Color',c_next, ...
        'LineWidth',1.2, 'HandleVisibility','off');
end

if showLegend
    col_idle  = colors(1,:);
    col_move  = colors(2,:);
    col_field = colors(3,:);
    hIdle  = plot(NaN,NaN,'-','Color',col_idle, 'LineWidth',1.2);
    hMove  = plot(NaN,NaN,'-','Color',col_move, 'LineWidth',1.2);
    hField = plot(NaN,NaN,'-','Color',col_field,'LineWidth',1.2);
    legend([hIdle hMove hField], {'Idle','Transport','Field work'}, ...
           'Location','best');
end

grid on;
ylabel(yLabel);
title(titleStr);
hold off;
end
