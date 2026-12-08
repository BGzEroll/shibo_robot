function plot_stick_tracking(folder)
% 用板上时间对齐摇杆、轮速和里程。画面坐标已按实测视频延迟对齐。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-09-stick-tracking';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
data = readtable(files{1},TextType='string');
data = data(data.complete==1,:);
fig = figure(Visible='off',Color='white',Position=[100 100 1200 760]);
tl = tiledlayout(fig,2,2,TileSpacing='compact');
title(tl,'双轮平衡车地面实测');
names = ["原固件","本次固件"];
colors = [0.35 0.45 0.54; 0.8 0.26 0.06];
for k = 1:3
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
    if k == 3, tag = "rock160x350"; else, tag = "step400x550"; end
    for j = 1:2
        if j == 1, q = data(data.version==0 & data.session~="product" & data.action==tag,:);
        else, q = data(data.session=="product" & data.action==tag,:); end
        if isempty(q), continue; end
        q = q(q.session==q.session(1) & q.trial==q.trial(1),:);
        if k == 2
            idx = find(diff(q.command_mm_s)<-100,1)+1;
            if ~isempty(idx)
                after = idx:height(q);
                plot(ax,q.elapsed_s(after)-q.elapsed_s(idx), ...
                    (q.distance_mm(after)-q.distance_mm(idx))/10, ...
                    LineWidth=1.7,Color=colors(j,:),DisplayName=names(j));
            end
        else
            if j == 1, stairs(ax,q.elapsed_s,q.command_mm_s/10,'--k',DisplayName='摇杆目标'); end
            plot(ax,q.elapsed_s,movmean(q.wheel_mm_s,9)/10, ...
                LineWidth=1.6,Color=colors(j,:),DisplayName=names(j));
        end
    end
    xlabel(ax,'时间（秒）'); legend(ax,Location='best');
    if k == 1, title(ax,'前推期间和松杆后的轮速'); ylabel(ax,'速度（厘米/秒）');
    elseif k == 2, title(ax,'从松杆瞬间起继续移动的距离'); ylabel(ax,'位移（厘米）');
    else, title(ax,'模拟手柄逐渐推过中点，连续六段'); ylabel(ax,'速度（厘米/秒）'); end
end
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
for side = ["yaw+28","yaw-28"]
    q = data(data.session=="product" & data.action==side,:);
    if isempty(q), continue; end
    q=q(q.trial==q.trial(1),:);
    if side=="yaw+28", label="左转"; else, label="右转"; end
    plot(ax,q.elapsed_s,cumtrapz(q.elapsed_s,q.yaw_rate_deg_s),LineWidth=1.7,DisplayName=label+"实测");
    plot(ax,q.elapsed_s,cumtrapz(q.elapsed_s,q.yaw_command_deg_s),'--',DisplayName=label+"目标");
end
title(ax,'独立左转和右转'); ylabel(ax,'转角（度）'); xlabel(ax,'时间（秒）'); legend(ax,Location='best');
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),'Resolution',150);
close(fig);
end
