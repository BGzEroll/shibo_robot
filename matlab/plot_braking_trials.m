function plot_braking_trials(measurements)
% 绘制起身失败记录和等行程输入补偿试验。参数是实测 CSV 所在目录。
if nargin == 0
    measurements = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'measurements');
end
failed = readtable(fullfile(measurements, '2026-12-06-speed-gain-trip.csv'));
results = readtable(fullfile(measurements, '2026-12-06-braking-results.csv'), TextType='string');
entry = find(failed.mode == 1, 1);
stop = find(failed.mode == 4 & failed.time_us > failed.time_us(entry), 1);
t = (failed.time_us - failed.time_us(entry)) * 1e-6;
fig = figure(Visible='off', Color='white', Position=[50 50 1090 510]);
layout = tiledlayout(fig, 1, 2, TileSpacing='compact', Padding='compact');
title(layout, '双轮地面调试：起身振荡与低速指令响应');
ax = nexttile(layout);
yyaxis(ax,'left');
p = plot(ax,t,rad2deg(failed.pitch_urad * 1e-6),LineWidth=1.5);
ylabel(ax,'俯仰角（度）');
yyaxis(ax,'right');
q = plot(ax,t,(failed.left_uNm+failed.right_uNm)/2000,LineWidth=1.4);
ylabel(ax,'双轮平均指令力矩（毫牛米）');
xline(ax,0,':','进入平衡',HandleVisibility='off');
xline(ax,t(stop),'--','保护停轮',LabelHorizontalAlignment='left',HandleVisibility='off');
xlim(ax,[-.45 t(stop)+.04]); grid(ax,'on');
xlabel(ax,'相对进入平衡的时间（秒）');
legend(ax,[p q],{'俯仰角','指令力矩'},Location='southwest');
title(ax,'纵向速度反馈提高 15%');
ax = nexttile(layout); hold(ax,'on');
for direction=[1 -1]
    subset = results(results.direction == direction,:);
    idx = subset.repeat + (subset.profile == "lead") * 0.23;
    if direction == 1
        symbol='o'; color=[0 .36 .60]; name='前进';
    else
        symbol='^'; color=[.75 .27 .03]; name='后退';
    end
    for kind=["plain","lead"]
        selected = subset.profile == kind;
        if kind=="plain"
            fillcolor='none'; suffix='普通脉冲';
        else
            fillcolor=color; suffix='带补偿';
        end
        scatter(ax,idx(selected),subset.signed_progress_mm(selected),45,symbol, ...
            MarkerEdgeColor=color,MarkerFaceColor=fillcolor,DisplayName=[name '，' suffix]);
    end
end
yline(ax,40,'k--','名义目标',HandleVisibility='off');
yline(ax,0,':',HandleVisibility='off'); grid(ax,'on');
ylim(ax,[-12 47]); xlim(ax,[.7 6.65]); xticks(ax,1:6);
xlabel(ax,'各指令各方向的重复次数');
ylabel(ax,'沿指令方向的净行程（毫米）');
title(ax,'指令回中约 3.5 秒后的轮里程');
legend(ax,Location='north',NumColumns=2);
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig, fullfile(measurements,'2026-12-06-braking-trials.png'), Resolution=145);
close(fig);
end
