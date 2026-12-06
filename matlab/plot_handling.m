function plot_handling(folder)
% 比对同次平衡中按顺序切换的两种纵向指令响应。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-06-handling';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
d = readtable(files{1},TextType='string');
fig = figure(Visible='off',Color='white',Position=[100 100 1100 720]);
tl = tiledlayout(fig,2,2,TileSpacing='compact');
title(tl,'手柄纵向指令跟踪 · 同车地面对照');
actions = ["repeat+","shuttle+","shuttle-","line+"];
titles = ["每 0.8 秒直接换向","200 毫米/秒短推与回中","300 毫米/秒短推与回中","100 毫米/秒直行往返"];
for k=1:numel(actions)
    ax=nexttile(tl); hold(ax,'on');
    for version=["old","new"]
        q=d(d.action==actions(k) & d.version==version,:);
        if isempty(q), continue; end
        if version=="old"
            stairs(ax,q.elapsed_s,q.command_mm_s,'--k',DisplayName='摇杆指令');
            label='原版';
        else
            label='调整后';
        end
        plot(ax,q.elapsed_s,movmean(q.speed_mm_s,11),LineWidth=1.2,DisplayName=label);
    end
    title(ax,titles(k)); xlabel(ax,'时间（秒）'); ylabel(ax,'轮速（毫米/秒）'); grid(ax,'on');
    legend(ax,Location='best');
end
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),Resolution=145); close(fig);
end
