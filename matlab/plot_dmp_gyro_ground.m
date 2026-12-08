function plot_dmp_gyro_ground(folder)
% 对照同一轮起身后的推杆、松杆和连续换向，另用轮里程核对独立左右转向。
if nargin == 0
    folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'measurements');
end
base = '2026-12-08-dmp-gyro-ground';
tmp = tempname; mkdir(tmp);
cleanup = onCleanup(@() rmdir(tmp,'s'));
files = gunzip(fullfile(folder,[base '.csv.gz']),tmp);
d = readtable(files{1},TextType='string');
fig = figure(Visible='off',Color='white',Position=[100 100 1160 710]);
tl = tiledlayout(fig,2,2,TileSpacing='compact');
title(tl,'四元数与三轴角速度 · 地面指令跟踪');
labels = ["原控制","推杆、换向和松杆时重设位置"];
colors = [0.00 0.45 0.74; 0.85 0.33 0.10];
for k = 1:3
    ax = nexttile(tl); hold(ax,'on');
    if k == 3, action = "rev300"; else, action = "pulse600"; end
    for v = 0:1
        q = d(d.session=="position" & d.version==v & d.action==action,:);
        q = q(q.trial==q.trial(1),:);
        t = q.elapsed_s;
        if k == 2
            off = find(diff(q.command_mm_s)<-500,1)+1;
            keep = t>=t(off) & t<t(off)+1.8;
            plot(ax,t(keep)-t(off),(q.distance_mm(keep)-q.distance_mm(off))/10, ...
                Color=colors(v+1,:),LineWidth=1.6,DisplayName=labels(v+1));
        else
            if v == 0, stairs(ax,t,q.command_mm_s/10,'--k',DisplayName='摇杆指令'); end
            plot(ax,t,movmean(q.speed_mm_s,11)/10,Color=colors(v+1,:),LineWidth=1.5,DisplayName=labels(v+1));
        end
    end
    xlabel(ax,'时间（秒）'); grid(ax,'on'); legend(ax,Location='best');
    if k==2
        ylabel(ax,'继续前行距离（厘米）'); title(ax,'前进满杆回中后的轮里程');
    else
        ylabel(ax,'轮速（厘米/秒）');
        if k==1, title(ax,'前后满杆短推'); else, title(ax,'每 0.6 秒直接换向'); end
    end
end
ax=nexttile(tl); hold(ax,'on');
for action = ["yaw+30","yaw-30"]
    q=d(d.session=="trial" & d.action==action,:);
    if action=="yaw+30", direction="左转"; else, direction="右转"; end
    plot(ax,q.elapsed_s,q.relative_heading_deg,DisplayName=direction+"轮里程");
    plot(ax,q.elapsed_s,cumtrapz(q.elapsed_s,q.yaw_rate_deg_s),'--',DisplayName=direction+"陀螺积分");
end
title(ax,'单独左右转向'); ylabel(ax,'相对航向（度）'); xlabel(ax,'时间（秒）');
grid(ax,'on'); legend(ax,Location='best');
set(findall(fig,'-property','FontName'),'FontName','Microsoft YaHei');
exportgraphics(fig,fullfile(folder,[base '.png']),'Resolution',150);
close(fig);
end
